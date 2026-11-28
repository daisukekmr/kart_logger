#include "storage.h"
#include "config.h"
#include "imu.h"
#include <SPI.h>
#include <SD.h>
#include <atomic>

// ATOMIC TF カードリーダー + AtomS3R (M5Stack 公式チュートリアル):
//   SCK=G7, MISO=G8, MOSI=G6, CS なし(-1), 25MHz
// 画面は別の SPI 配線 (G15/G21/G14) なので、microSD は別の SPI ホスト (HSPI) を使う。
namespace {

constexpr int SD_SCK = 7, SD_MISO = 8, SD_MOSI = 6, SD_CS = -1;
constexpr uint32_t SD_FREQ_FAST = 25000000;
constexpr uint32_t SD_FREQ_SAFE = 4000000;

constexpr uint32_t LOOP_MS        = 50;     // 書き込みタスクの周期
constexpr uint32_t FLUSH_MS       = 1000;   // 1 秒ごとにカードへ確定 (SPEC 4章)
constexpr uint32_t META_MS        = 10000;  // meta.txt を書き直す間隔
constexpr uint32_t RETRY_MS       = 5000;   // エラー時の再試行間隔 (SPEC 4章)

SPIClass s_spi(HSPI);
bool s_mounted = false;

storage::Settings s_set;
int s_act_acc = 0, s_act_gyr = 0;

std::atomic<storage::Status> s_status{storage::Status::Init};
char s_err[24] = "";
std::atomic<int> s_session{0};
std::atomic<uint32_t> s_session_start{0};

File f_imu, f_gps, f_evt;
char s_dir[24];
uint32_t s_drop_base = 0;

// メインループ -> 書き込みタスク
struct EventMsg { uint32_t t_ms; char type[12]; char note[32]; };
QueueHandle_t s_evq;
std::atomic<bool> s_toggle_req{false};

// 文字列の組み立て用バッファ
constexpr size_t LINEBUF = 16384;
char* s_line = nullptr;

void setError(const char* why) {
  strlcpy(s_err, why, sizeof(s_err));
  s_status = storage::Status::Error;
  Serial.printf("[sd] ERROR: %s\n", why);
}

bool mount() {
  if (s_mounted) { SD.end(); s_mounted = false; }
  if (SD.begin(SD_CS, s_spi, SD_FREQ_FAST) || (SD.end(), SD.begin(SD_CS, s_spi, SD_FREQ_SAFE))) {
    if (SD.cardType() != CARD_NONE) { s_mounted = true; return true; }
    SD.end();
  }
  return false;
}

// カードが実際に応答するか (抜かれていないか) を確認する
bool cardAlive() {
  static uint8_t sec[512];
  return SD.readRAW(sec, 0);
}

void trim(char* s) {
  char* p = s; while (*p == ' ' || *p == '\t') p++;
  memmove(s, p, strlen(p) + 1);
  int n = strlen(s);
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\r' || s[n - 1] == '\n')) s[--n] = 0;
}

bool validId(const char* id) {
  int n = strlen(id);
  if (n < 1 || n > 7) return false;
  for (int i = 0; i < n; i++) if (!isalnum((unsigned char)id[i]) && id[i] != '_' && id[i] != '-') return false;
  return true;
}

void writeDefaultConfig(const storage::Settings& s) {
  File f = SD.open("/config.txt", FILE_WRITE);
  if (!f) return;
  f.printf("# Kart telemetry logger settings\n");
  f.printf("# device_id: 1-7 letters/digits, shown on screen and used as folder name\n");
  f.printf("device_id=%s\n", s.device_id);
  f.printf("# IMU range. acc_range_g: 2/4/8/16, gyr_range_dps: 125/250/500/1000/2000\n");
  f.printf("acc_range_g=%d\n", s.acc_range_g);
  f.printf("gyr_range_dps=%d\n", s.gyr_range_dps);
  f.close();
}

void readConfig(storage::Settings& s) {
  File f = SD.open("/config.txt", FILE_READ);
  if (!f) { writeDefaultConfig(s); return; }
  char line[96];
  while (f.available()) {
    size_t n = f.readBytesUntil('\n', line, sizeof(line) - 1);
    line[n] = 0;
    trim(line);
    if (line[0] == '#' || line[0] == 0) continue;
    char* eq = strchr(line, '=');
    if (!eq) continue;
    *eq = 0;
    char* key = line; char* val = eq + 1;
    trim(key); trim(val);
    if (!strcmp(key, "device_id") && validId(val)) strlcpy(s.device_id, val, sizeof(s.device_id));
    else if (!strcmp(key, "acc_range_g")) s.acc_range_g = atoi(val);
    else if (!strcmp(key, "gyr_range_dps")) s.gyr_range_dps = atoi(val);
  }
  f.close();
}

// /<ID>/ の下の S#### の最大値 + 1
int nextSessionNo(const char* base) {
  int maxno = 0;
  File d = SD.open(base);
  if (!d) return 1;
  for (File e = d.openNextFile(); e; e = d.openNextFile()) {
    const char* nm = e.name();
    const char* slash = strrchr(nm, '/');
    if (slash) nm = slash + 1;
    if (e.isDirectory() && nm[0] == 'S' && strlen(nm) == 5) {
      bool digits = true;
      for (int i = 1; i < 5; i++) if (!isdigit((unsigned char)nm[i])) digits = false;
      if (digits) { int v = atoi(nm + 1); if (v > maxno) maxno = v; }
    }
    e.close();
  }
  d.close();
  return maxno + 1;
}

void writeMeta(const char* end_reason) {
  char path[40];
  snprintf(path, sizeof(path), "%s/meta.txt", s_dir);
  File f = SD.open(path, FILE_WRITE);
  if (!f) return;
  f.printf("device_id=%s\n", s_set.device_id);
  f.printf("firmware=%s\n", FW_VERSION);
  f.printf("session=S%04d\n", s_session.load());
  f.printf("start_t_ms=%lu\n", (unsigned long)s_session_start.load());
  f.printf("acc_range_g=%d\n", s_act_acc);
  f.printf("gyr_range_dps=%d\n", s_act_gyr);
  f.printf("imu_period_ms=%d\n", IMU_PERIOD_MS);
  f.printf("first_fix_utc=\n");       // 段階(3)で記入
  f.printf("first_fix_t_ms=\n");      // 段階(3)で記入
  f.printf("dropped_imu_samples=%lu\n", (unsigned long)(imu::dropped() - s_drop_base));
  f.printf("updated_t_ms=%lu\n", (unsigned long)millis());
  f.printf("end=%s\n", end_reason);
  f.close();
}

void closeFiles() {
  if (f_imu) f_imu.close();
  if (f_gps) f_gps.close();
  if (f_evt) f_evt.close();
}

void discardPending() {
  ImuSample s;
  while (imu::pop(s)) {}
  EventMsg m;
  while (xQueueReceive(s_evq, &m, 0) == pdTRUE) {}
}

bool openSession() {
  readConfig(s_set);  // device_id はセッションごとに読み直す (レンジは起動時のみ反映)

  char base[16];
  snprintf(base, sizeof(base), "/%s", s_set.device_id);
  if (!SD.exists(base) && !SD.mkdir(base)) { setError("MKDIR FAIL"); return false; }

  int no = nextSessionNo(base);
  if (no > 9999) { setError("SESSION FULL"); return false; }
  snprintf(s_dir, sizeof(s_dir), "%s/S%04d", base, no);
  if (!SD.mkdir(s_dir)) { setError("MKDIR FAIL"); return false; }

  char p[40];
  snprintf(p, sizeof(p), "%s/imu.csv", s_dir);   f_imu = SD.open(p, FILE_WRITE);
  snprintf(p, sizeof(p), "%s/gps.csv", s_dir);   f_gps = SD.open(p, FILE_WRITE);
  snprintf(p, sizeof(p), "%s/event.csv", s_dir); f_evt = SD.open(p, FILE_WRITE);
  if (!f_imu || !f_gps || !f_evt) { closeFiles(); setError("FILE OPEN FAIL"); return false; }

  f_imu.print("t_ms,ax,ay,az,gx,gy,gz\n");
  f_gps.print("t_ms,utc,lat,lon,speed_kmh,course_deg,alt_m,sats,hdop,fix\n");
  f_evt.print("t_ms,type,note\n");

  // 開始前に貯まったサンプルは捨て、ここから数え直す
  discardPending();
  s_drop_base = imu::dropped();
  s_session = no;
  s_session_start = millis();
  writeMeta("running");
  f_imu.flush(); f_gps.flush(); f_evt.flush();

  s_status = storage::Status::Recording;
  Serial.printf("[sd] session start %s\n", s_dir);
  return true;
}

void stopSession(const char* reason) {
  if (f_evt) f_evt.printf("%lu,stop,%s\n", (unsigned long)millis(), reason);
  writeMeta(reason);
  closeFiles();
  Serial.printf("[sd] session stop %s (%s)\n", s_dir, reason);
}

// 貯まったデータを書き出す。失敗したら false。
bool drainAndWrite() {
  // IMU
  size_t n = 0;
  ImuSample s;
  while (imu::pop(s)) {
    n += snprintf(s_line + n, LINEBUF - n, "%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n",
                  (unsigned long)s.t_ms, s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
    if (n > LINEBUF - 128) {
      if (f_imu.write((const uint8_t*)s_line, n) != n) return false;
      n = 0;
    }
  }
  if (n && f_imu.write((const uint8_t*)s_line, n) != n) return false;

  // イベント
  EventMsg m;
  while (xQueueReceive(s_evq, &m, 0) == pdTRUE) {
    int k = snprintf(s_line, LINEBUF, "%lu,%s,%s\n", (unsigned long)m.t_ms, m.type, m.note);
    if (f_evt.write((const uint8_t*)s_line, k) != (size_t)k) return false;
  }
  return true;
}

void writerTask(void*) {
  uint32_t next_retry = 0, last_flush = millis(), last_meta = millis();
  for (;;) {
    uint32_t now = millis();
    bool toggle = s_toggle_req.exchange(false);
    storage::Status st = s_status.load();

    if (st == storage::Status::Recording) {
      if (toggle) {
        stopSession("button");
        s_session = 0;
        s_status = storage::Status::Stopped;
      } else if (!drainAndWrite()) {
        closeFiles();
        setError("SD WRITE FAIL");
        next_retry = now + RETRY_MS;
      } else if (now - last_flush >= FLUSH_MS) {
        last_flush = now;
        f_imu.flush(); f_gps.flush(); f_evt.flush();
        if (!cardAlive()) { closeFiles(); setError("NO SD CARD"); next_retry = now + RETRY_MS; }
        else if (now - last_meta >= META_MS) { last_meta = now; writeMeta("running"); }
      }
    } else if (st == storage::Status::Stopped) {
      discardPending();
      if (toggle) {
        if (!(s_mounted && cardAlive()) && !mount()) { setError("NO SD CARD"); next_retry = now + RETRY_MS; }
        else if (openSession()) { last_flush = last_meta = now; }
        else next_retry = now + RETRY_MS;
      }
    } else {  // Init / Error: 5 秒ごとに再試行
      discardPending();
      if ((int32_t)(now - next_retry) >= 0) {
        if (!mount()) setError("NO SD CARD");
        else if (openSession()) { last_flush = last_meta = now; }
        next_retry = now + RETRY_MS;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(LOOP_MS));
  }
}

}  // namespace

namespace storage {

Settings loadSettings(const char* fallback_id) {
  Settings s;
  strlcpy(s.device_id, fallback_id, sizeof(s.device_id));
  s.acc_range_g = DEFAULT_ACC_RANGE_G;
  s.gyr_range_dps = DEFAULT_GYR_RANGE_DPS;
  s_spi.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (mount()) readConfig(s);
  s_set = s;
  return s;
}

void start(const Settings& s, int actual_acc_g, int actual_gyr_dps) {
  s_set = s;
  s_act_acc = actual_acc_g;
  s_act_gyr = actual_gyr_dps;
  s_line = (char*)ps_malloc(LINEBUF);
  if (!s_line) s_line = (char*)malloc(LINEBUF);
  s_evq = xQueueCreate(32, sizeof(EventMsg));
  xTaskCreatePinnedToCore(writerTask, "writer", 8192, nullptr, 2, nullptr, 0);
}

void requestToggle() { s_toggle_req = true; }

void logEvent(uint32_t t_ms, const char* type, const char* note) {
  if (s_status.load() != Status::Recording) return;
  EventMsg m;
  m.t_ms = t_ms;
  strlcpy(m.type, type, sizeof(m.type));
  strlcpy(m.note, note ? note : "", sizeof(m.note));
  xQueueSend(s_evq, &m, 0);
}

Status status() { return s_status.load(); }
const char* errorText() { return s_err; }
const char* deviceId() { return s_set.device_id; }
int sessionNo() { return s_session.load(); }
uint32_t sessionStartMs() { return s_session_start.load(); }

}  // namespace storage
