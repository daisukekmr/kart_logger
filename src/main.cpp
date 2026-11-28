// 段階(1): 画面と IMU の動作確認
//  - 装置ID (MAC 下4桁)、経過時間、状態色を表示
//  - IMU を 100Hz で別タスク計測し、値と計測間隔を画面とシリアルに出す
//  - 短押し: 白く 1 秒光る (マーカー)  / 2 秒長押し: 停止 <-> 再開
#include <M5Unified.h>
#include <esp_mac.h>
#include "config.h"
#include "imu.h"
#include "ui.h"

static char g_device_id[8];
static bool g_recording = true;
static uint32_t g_session_start_ms = 0;
static bool g_imu_ok = false;

static ImuSample g_last{};
static imu::Stats g_last_stats{};
static uint32_t g_samples_this_sec = 0;

static void makeDeviceIdFromMac() {
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(g_device_id, sizeof(g_device_id), "%02X%02X", mac[4], mac[5]);
}

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  M5.begin(cfg);
  btStop();  // Bluetooth は使わない (Wi-Fi は起動しない)

  M5.BtnA.setHoldThresh(LONG_PRESS_MS);
  ui::begin();
  makeDeviceIdFromMac();

  // 起動時の確認表示: PSRAM 容量と IMU レンジ
  g_imu_ok = imu::begin(DEFAULT_ACC_RANGE_G, DEFAULT_GYR_RANGE_DPS);
  char l1[24], l2[32];
  snprintf(l1, sizeof(l1), "IMU %s", g_imu_ok ? "OK" : "NG");
  snprintf(l2, sizeof(l2), "+-%dg +-%ddps PSRAM%uMB", imu::accRangeG(), imu::gyrRangeDps(),
           (unsigned)(ESP.getPsramSize() / (1024 * 1024)));
  ui::message(l1, l2, g_imu_ok ? TFT_BLUE : TFT_RED);
  Serial.printf("\n[boot] fw=%s id=%s imu=%s acc=+-%dg gyr=+-%ddps psram=%u\n", FW_VERSION, g_device_id,
                g_imu_ok ? "OK" : "NG", imu::accRangeG(), imu::gyrRangeDps(), (unsigned)ESP.getPsramSize());
  delay(2000);

  if (g_imu_ok) imu::startTask();
  g_session_start_ms = millis();
}

void loop() {
  M5.update();

  // ボタン
  if (M5.BtnA.wasHold()) {
    g_recording = !g_recording;
    if (g_recording) g_session_start_ms = millis();
    Serial.printf("[btn] long press -> %s\n", g_recording ? "START" : "STOP");
  } else if (M5.BtnA.wasClicked()) {
    if (g_recording) ui::flash();
    Serial.printf("[btn] marker t_ms=%lu\n", (unsigned long)millis());
  }

  // IMU サンプルを取り出す (段階2 以降はここで microSD 用バッファへ渡す)
  ImuSample s;
  while (imu::pop(s)) {
    g_last = s;
    g_samples_this_sec++;
  }

  // 1 秒ごとに計測間隔の統計を出す
  static uint32_t last_stat = 0;
  if (millis() - last_stat >= 1000) {
    last_stat = millis();
    g_last_stats = imu::takeStats();
    Serial.printf("[imu] n=%lu dt=%.2f..%.2fms err=%lu drop=%lu a=(%.3f,%.3f,%.3f)g g=(%.1f,%.1f,%.1f)dps\n",
                  (unsigned long)g_samples_this_sec, g_last_stats.min_us / 1000.0f, g_last_stats.max_us / 1000.0f,
                  (unsigned long)g_last_stats.read_errors, (unsigned long)imu::dropped(),
                  g_last.ax, g_last.ay, g_last.az, g_last.gx, g_last.gy, g_last.gz);
    g_samples_this_sec = 0;
  }

  // 画面は 5Hz で更新
  static uint32_t last_draw = 0;
  if (millis() - last_draw >= 200) {
    last_draw = millis();
    char m1[32], m2[32];
    snprintf(m1, sizeof(m1), "a%+.2f %+.2f %+.2f", g_last.ax, g_last.ay, g_last.az);
    if (g_last_stats.count > 0)
      snprintf(m2, sizeof(m2), "dt %.1f-%.1fms", g_last_stats.min_us / 1000.0f, g_last_stats.max_us / 1000.0f);
    else
      snprintf(m2, sizeof(m2), "dt --");
    ui::View v;
    v.state = !g_imu_ok ? ui::State::Error : (g_recording ? ui::State::RecNoFix : ui::State::Stopped);
    v.device_id = g_device_id;
    v.elapsed_s = (millis() - g_session_start_ms) / 1000;
    v.sats = -1;
    v.fix = false;
    v.msg = g_imu_ok ? m1 : "IMU ERROR";
    v.msg2 = g_imu_ok ? m2 : nullptr;
    ui::draw(v);
  }

  delay(5);
}
