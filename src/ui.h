#pragma once
#include <Arduino.h>

namespace ui {

// 背景色で示す状態 (SPEC 4章)
enum class State {
  RecFix,    // 緑: 記録中かつ測位あり
  RecNoFix,  // 黄: 記録中だが未測位
  Error,     // 赤: エラーで記録できていない
  Stopped,   // 灰: 長押しで停止中
};

struct View {
  State state;
  const char* device_id;
  uint32_t elapsed_s;
  int sats;          // -1 = 不明
  bool fix;
  const char* msg;   // 下段の小さい文字 (エラー理由など)。nullptr 可
  const char* msg2;  // 2 行目。nullptr 可
};

void begin();
void draw(const View& v);
void flash();                  // 1 秒間白く光らせる
void message(const char* l1, const char* l2, uint16_t bg);  // 起動時などの全画面メッセージ

}  // namespace ui
