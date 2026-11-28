#pragma once
#include <Arduino.h>

// BMI270 から読んだ 1 サンプル (装置の軸のまま、フィルタなし)
struct ImuSample {
  uint32_t t_ms;           // 読んだ時点の millis()
  float ax, ay, az;        // [g]
  float gx, gy, gz;        // [deg/s]
};

namespace imu {

// M5.begin() の後に呼ぶ。レンジを BMI270 に直接設定し、読み戻して確認する。
bool begin(int acc_range_g, int gyr_range_dps);

// 100Hz の計測タスクを開始する。
void startTask();

// 計測タスクが貯めたサンプルを 1 件取り出す。無ければ false。
bool pop(ImuSample& out);

// バッファあふれで捨てたサンプル数
uint32_t dropped();

// 実際に設定されたレンジ (読み戻し値)
int accRangeG();
int gyrRangeDps();

// 計測間隔の統計。呼ぶたびにリセットされる。
struct Stats {
  uint32_t count;
  uint32_t min_us;
  uint32_t max_us;
  uint32_t read_errors;
};
Stats takeStats();

}  // namespace imu
