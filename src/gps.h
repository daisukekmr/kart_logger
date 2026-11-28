#pragma once
#include <Arduino.h>

// gps.csv の 1 行 (1 測位エポック = 同じ時刻の GGA + RMC)
struct GpsRow {
  uint32_t t_ms;     // そのエポックの最初のセンテンスを受信し始めた時点の millis()
  char utc[26];      // ISO 8601 (0.1 秒まで)。日付が未取得なら空
  bool has_pos;  double lat, lon;
  bool has_speed; float speed_kmh;
  bool has_course; float course_deg;
  bool has_alt;  float alt_m;
  bool has_sats; int sats;
  bool has_hdop; float hdop;
  int fix;           // GGA の測位品質 (0 = 未測位)
};

namespace gps {

// GPS 受信タスクを開始する (接続の向きと速度は自動判別)。記録の開始は待たせない。
void start();

bool linkOk();        // 直近 2 秒以内に正しいセンテンスを受信したか
bool fixed();         // 測位中か
int sats();           // 捕捉衛星数 (-1 = 不明)
int epochsPerSec();   // 直近 1 秒の行数 (10 なら 10Hz)
const char* portInfo();  // 判別した接続 (例 "RX2 TX1 115200")

// 書き込み側が 1 行ずつ取り出す
bool pop(GpsRow& out);
uint32_t dropped();

}  // namespace gps
