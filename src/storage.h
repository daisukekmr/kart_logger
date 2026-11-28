#pragma once
#include <Arduino.h>

// microSD への記録を担当する。書き込みはすべて専用タスク (コア0) で行う。
namespace storage {

enum class Status {
  Init,       // 起動直後
  Recording,  // 記録中
  Stopped,    // 長押しで停止中
  Error,      // microSD が無い・書けない (5 秒ごとに再試行)
};

// 起動時の設定値 (config.txt から読む。読めなければ初期値)
struct Settings {
  char device_id[8];
  int acc_range_g;
  int gyr_range_dps;
};

// microSD をマウントして config.txt を読む (無ければ作る)。
// 起動時に 1 回、IMU 初期化より前に呼ぶ。カードが無くても初期値で返る。
Settings loadSettings(const char* fallback_id);

// 書き込みタスクを開始する。actual_* は IMU に実際に設定されたレンジ (meta.txt 用)。
void start(const Settings& s, int actual_acc_g, int actual_gyr_dps);

// 長押し: 記録中なら停止、停止中なら新しいセッションを開始
void requestToggle();

// event.csv に 1 行追加する (記録中のみ)
void logEvent(uint32_t t_ms, const char* type, const char* note);

Status status();
const char* errorText();     // Error 時の理由
const char* deviceId();
int sessionNo();             // 記録中のセッション番号 (無ければ 0)
uint32_t sessionStartMs();   // セッション開始時の millis()

}  // namespace storage
