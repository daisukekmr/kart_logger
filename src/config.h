#pragma once

#define FW_VERSION "0.3.0-stage3"

// IMU レンジの初期値 (SPEC 5章)。段階(2)以降は config.txt で上書きできるようにする。
#define DEFAULT_ACC_RANGE_G   8
#define DEFAULT_GYR_RANGE_DPS 500

// IMU サンプリング周期 [ms]
#define IMU_PERIOD_MS 10

// ボタン長押しと判定する時間 [ms]
#define LONG_PRESS_MS 2000
