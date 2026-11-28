// カート用テレメトリーロガー (SPEC.md)
//  - 電源オンで microSD / IMU / GPS を初期化し、測位を待たずに記録を始める
//  - IMU 100Hz (imu.cpp, コア1) / GPS 10Hz (gps.cpp, コア0) / microSD 書き込み (storage.cpp, コア0)
//  - 短押し: event.csv に marker を記録し、画面を 1 秒白く光らせる
//  - 2 秒長押し: 記録停止 <-> 新しいセッション開始
#include <M5Unified.h>
#include <esp_mac.h>
#include "config.h"
#include "imu.h"
#include "storage.h"
#include "gps.h"
#include "ui.h"

static char g_mac_id[8];
static bool g_imu_ok = false;
static imu::Stats g_last_stats{};

static void makeDeviceIdFromMac() {
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(g_mac_id, sizeof(g_mac_id), "%02X%02X", mac[4], mac[5]);
}

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  M5.begin(cfg);
  btStop();  // Bluetooth は使わない (Wi-Fi は起動しない)
  // microSD を CS 線なし (公式チュートリアルどおり CS=-1) で使うと出る警告を止める
  esp_log_level_set("gpio", ESP_LOG_NONE);

  M5.BtnA.setHoldThresh(LONG_PRESS_MS);
  ui::begin();
  makeDeviceIdFromMac();

  // 1. microSD の config.txt を読む (無ければ MAC から ID を作ってファイルを生成)
  storage::Settings set = storage::loadSettings(g_mac_id);

  // 2. IMU を設定したレンジで初期化
  g_imu_ok = imu::begin(set.acc_range_g, set.gyr_range_dps);
  char l1[24], l2[32];
  snprintf(l1, sizeof(l1), "%s IMU %s", set.device_id, g_imu_ok ? "OK" : "NG");
  snprintf(l2, sizeof(l2), "+-%dg +-%ddps %s", imu::accRangeG(), imu::gyrRangeDps(), FW_VERSION);
  ui::message(l1, l2, g_imu_ok ? TFT_BLUE : TFT_RED);
  Serial.printf("\n[boot] fw=%s id=%s imu=%s acc=+-%dg gyr=+-%ddps psram=%u\n", FW_VERSION, set.device_id,
                g_imu_ok ? "OK" : "NG", imu::accRangeG(), imu::gyrRangeDps(), (unsigned)ESP.getPsramSize());
  delay(1500);

  // 3. 計測タスクと書き込みタスクを開始 (GPS の測位は待たない)
  if (g_imu_ok) imu::startTask();
  storage::start(set, imu::accRangeG(), imu::gyrRangeDps());
  // 4. GPS (接続の判別と 10Hz 設定は GPS タスクの中で行い、毎回の起動で送る)
  gps::start();
}

void loop() {
  M5.update();
  storage::Status st = storage::status();

  // ボタン
  if (M5.BtnA.wasHold()) {
    storage::requestToggle();
    Serial.println("[btn] long press");
  } else if (M5.BtnA.wasClicked()) {
    if (st == storage::Status::Recording) {
      storage::logEvent(millis(), "marker", "button");
      ui::flash();
    }
    Serial.printf("[btn] marker t_ms=%lu\n", (unsigned long)millis());
  }

  // 1 秒ごとに計測間隔の統計をシリアルへ
  static uint32_t last_stat = 0;
  if (millis() - last_stat >= 1000) {
    last_stat = millis();
    g_last_stats = imu::takeStats();
    Serial.printf("[t=%lu] [imu] n=%lu dt=%.2f..%.2fms err=%lu drop=%lu sd=%d S%04d | [gps] %s %dHz sats=%d fix=%d\n",
                  (unsigned long)millis(), (unsigned long)g_last_stats.count, g_last_stats.min_us / 1000.0f, g_last_stats.max_us / 1000.0f,
                  (unsigned long)g_last_stats.read_errors, (unsigned long)imu::dropped(), (int)st,
                  storage::sessionNo(), gps::portInfo(), gps::epochsPerSec(), gps::sats(), (int)gps::fixed());
  }

  // 画面は 5Hz で更新
  static uint32_t last_draw = 0;
  if (millis() - last_draw >= 200) {
    last_draw = millis();
    char m1[24], m2[24];
    ui::View v;
    v.device_id = storage::deviceId();
    v.sats = gps::sats();
    v.fix = gps::fixed();
    v.elapsed_s = 0;
    v.msg = m1;
    v.msg2 = m2;
    m2[0] = 0;
    switch (st) {
      case storage::Status::Recording:
        v.state = gps::fixed() ? ui::State::RecFix : ui::State::RecNoFix;
        v.elapsed_s = (millis() - storage::sessionStartMs()) / 1000;
        snprintf(m1, sizeof(m1), "S%04d GPS %dHz", storage::sessionNo(), gps::epochsPerSec());
        snprintf(m2, sizeof(m2), "%s", gps::linkOk() ? gps::portInfo() : "NO GPS DATA");
        break;
      case storage::Status::Stopped:
        v.state = ui::State::Stopped;
        snprintf(m1, sizeof(m1), "hold 2s: new");
        break;
      case storage::Status::Init:
        v.state = ui::State::Stopped;
        snprintf(m1, sizeof(m1), "STARTING");
        break;
      default:
        v.state = ui::State::Error;
        snprintf(m1, sizeof(m1), "%s", storage::errorText());
        snprintf(m2, sizeof(m2), "retry every 5s");
        break;
    }
    if (!g_imu_ok) { v.state = ui::State::Error; snprintf(m1, sizeof(m1), "IMU ERROR"); }
    ui::draw(v);
  }

  delay(5);
}
