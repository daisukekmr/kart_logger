#include "imu.h"
#include "config.h"
#include <M5Unified.h>
#include <atomic>

// AtomS3R: BMI270 は内部 I2C (SCL=G0, SDA=G45) のアドレス 0x68 (M5Stack 公式ドキュメント)
// 初期化 (設定ファイルの転送、BMM150 の補助 I2C 設定) は M5Unified に任せ、
// レンジ・ODR だけをここで上書きし、生データを自前で換算する。
namespace {

constexpr uint8_t  ADDR     = 0x68;
constexpr uint32_t I2C_FREQ = 400000;

// BMI270 レジスタ
constexpr uint8_t REG_CHIP_ID   = 0x00;  // 0x24
constexpr uint8_t REG_DATA_ACC  = 0x0C;  // ACC X/Y/Z, 続けて GYR X/Y/Z (各 16bit LE)
constexpr uint8_t REG_ACC_CONF  = 0x40;
constexpr uint8_t REG_ACC_RANGE = 0x41;
constexpr uint8_t REG_GYR_CONF  = 0x42;
constexpr uint8_t REG_GYR_RANGE = 0x43;
constexpr uint8_t REG_PWR_CONF  = 0x7C;
constexpr uint8_t REG_PWR_CTRL  = 0x7D;

int   s_acc_g   = DEFAULT_ACC_RANGE_G;
int   s_gyr_dps = DEFAULT_GYR_RANGE_DPS;
float s_acc_scale = 0;
float s_gyr_scale = 0;

// 計測タスク -> 書き込み側 の単方向リングバッファ (PSRAM)
constexpr uint32_t CAP = 4096;  // 約 40 秒分
ImuSample* s_buf = nullptr;
std::atomic<uint32_t> s_head{0};  // 書き込み位置 (計測タスクのみ更新)
std::atomic<uint32_t> s_tail{0};  // 読み出し位置 (取り出し側のみ更新)
std::atomic<uint32_t> s_drop{0};

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
imu::Stats s_stats = {0, UINT32_MAX, 0, 0};

uint8_t rd(uint8_t reg) { return M5.In_I2C.readRegister8(ADDR, reg, I2C_FREQ); }
void wr(uint8_t reg, uint8_t v) {
  M5.In_I2C.writeRegister8(ADDR, reg, v, I2C_FREQ);
  delay(2);  // 省電力モード中の書き込み間隔 (450us 以上) を確保
}

uint8_t accCode(int g) {
  switch (g) { case 2: return 0; case 4: return 1; case 16: return 3; default: return 2; }  // 2 = ±8g
}
uint8_t gyrCode(int dps) {
  switch (dps) { case 2000: return 0; case 1000: return 1; case 250: return 3; case 125: return 4; default: return 2; }  // 2 = ±500
}
int accFromCode(uint8_t c) { static const int t[] = {2, 4, 8, 16}; return t[c & 0x03]; }
int gyrFromCode(uint8_t c) { static const int t[] = {2000, 1000, 500, 250, 125, 125, 125, 125}; return t[c & 0x07]; }

void push(const ImuSample& s) {
  uint32_t h = s_head.load(std::memory_order_relaxed);
  uint32_t t = s_tail.load(std::memory_order_acquire);
  if (h - t >= CAP) { s_drop.fetch_add(1); return; }
  s_buf[h % CAP] = s;
  s_head.store(h + 1, std::memory_order_release);
}

void imuTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t prev_us = 0;
  uint8_t b[12];
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS));
    uint32_t now_us = micros();
    uint32_t now_ms = millis();
    bool ok = M5.In_I2C.readRegister(ADDR, REG_DATA_ACC, b, sizeof(b), I2C_FREQ);
    if (ok) {
      int16_t r[6];
      for (int i = 0; i < 6; i++) r[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
      ImuSample s;
      s.t_ms = now_ms;
      s.ax = r[0] * s_acc_scale; s.ay = r[1] * s_acc_scale; s.az = r[2] * s_acc_scale;
      s.gx = r[3] * s_gyr_scale; s.gy = r[4] * s_gyr_scale; s.gz = r[5] * s_gyr_scale;
      push(s);
    }
    portENTER_CRITICAL(&s_mux);
    if (!ok) s_stats.read_errors++;
    if (prev_us != 0) {
      uint32_t d = now_us - prev_us;
      if (d < s_stats.min_us) s_stats.min_us = d;
      if (d > s_stats.max_us) s_stats.max_us = d;
    }
    s_stats.count++;
    portEXIT_CRITICAL(&s_mux);
    prev_us = now_us;
  }
}

}  // namespace

namespace imu {

bool begin(int acc_range_g, int gyr_range_dps) {
  if (!s_buf) {
    s_buf = (ImuSample*)ps_malloc(sizeof(ImuSample) * CAP);
    if (!s_buf) s_buf = (ImuSample*)malloc(sizeof(ImuSample) * CAP);
    if (!s_buf) return false;
  }
  if (rd(REG_CHIP_ID) != 0x24) return false;

  wr(REG_PWR_CONF, rd(REG_PWR_CONF) & ~0x01);   // adv_power_save を切る
  wr(REG_PWR_CTRL, rd(REG_PWR_CTRL) | 0x06);    // 加速度・ジャイロを有効
  wr(REG_ACC_CONF, 0xA9);                       // 性能優先, 通常帯域, ODR 200Hz
  wr(REG_ACC_RANGE, accCode(acc_range_g));
  wr(REG_GYR_CONF, 0xE9);                       // 性能優先, 通常帯域, ODR 200Hz
  wr(REG_GYR_RANGE, gyrCode(gyr_range_dps));
  delay(20);

  // 読み戻して、実際に入った値でレンジを決める
  s_acc_g   = accFromCode(rd(REG_ACC_RANGE));
  s_gyr_dps = gyrFromCode(rd(REG_GYR_RANGE));
  s_acc_scale = (float)s_acc_g / 32768.0f;
  s_gyr_scale = (float)s_gyr_dps / 32768.0f;
  return s_acc_g == accFromCode(accCode(acc_range_g)) &&
         s_gyr_dps == gyrFromCode(gyrCode(gyr_range_dps));
}

void startTask() {
  // コア1・高優先度で動かし、microSD 書き込み (後の段階でコア0) に邪魔されないようにする
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
}

bool pop(ImuSample& out) {
  uint32_t t = s_tail.load(std::memory_order_relaxed);
  uint32_t h = s_head.load(std::memory_order_acquire);
  if (t == h) return false;
  out = s_buf[t % CAP];
  s_tail.store(t + 1, std::memory_order_release);
  return true;
}

uint32_t dropped() { return s_drop.load(); }
int accRangeG() { return s_acc_g; }
int gyrRangeDps() { return s_gyr_dps; }

Stats takeStats() {
  portENTER_CRITICAL(&s_mux);
  Stats s = s_stats;
  s_stats = {0, UINT32_MAX, 0, 0};
  portEXIT_CRITICAL(&s_mux);
  return s;
}

}  // namespace imu
