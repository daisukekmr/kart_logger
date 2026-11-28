#include "ui.h"
#include <M5Unified.h>

namespace {
M5Canvas s_canvas(&M5.Display);
uint32_t s_flash_until = 0;

uint16_t bgColor(ui::State s) {
  switch (s) {
    case ui::State::RecFix:   return TFT_GREEN;
    case ui::State::RecNoFix: return TFT_YELLOW;
    case ui::State::Error:    return TFT_RED;
    default:                  return TFT_DARKGREY;
  }
}

void centerText(const char* s, int y, int size) {
  s_canvas.setTextSize(size);
  int w = s_canvas.textWidth(s);
  s_canvas.setCursor((s_canvas.width() - w) / 2, y);
  s_canvas.print(s);
}
}  // namespace

namespace ui {

void begin() {
  s_canvas.setPsram(false);
  s_canvas.createSprite(M5.Display.width(), M5.Display.height());
  s_canvas.setTextFont(1);
}

void flash() { s_flash_until = millis() + 1000; }

void draw(const View& v) {
  if ((int32_t)(s_flash_until - millis()) > 0) {
    s_canvas.fillSprite(TFT_WHITE);
    s_canvas.setTextColor(TFT_BLACK);
    centerText("MARK", 50, 4);
    s_canvas.pushSprite(0, 0);
    return;
  }

  uint16_t bg = bgColor(v.state);
  uint16_t fg = (v.state == State::Error || v.state == State::Stopped) ? TFT_WHITE : TFT_BLACK;
  s_canvas.fillSprite(bg);
  s_canvas.setTextColor(fg);

  // 1 段目: 装置ID
  centerText(v.device_id, 4, 3);

  // 2 段目: 経過時間 mm:ss (60 分以上は h:mm 表示)
  char t[12];
  uint32_t e = v.elapsed_s;
  if (e < 3600) snprintf(t, sizeof(t), "%02lu:%02lu", (unsigned long)(e / 60), (unsigned long)(e % 60));
  else          snprintf(t, sizeof(t), "%luh%02lu", (unsigned long)(e / 3600), (unsigned long)((e / 60) % 60));
  centerText(v.state == State::Stopped ? "STOP" : t, 34, 4);

  // 3 段目: 衛星数と測位状態
  char g[20];
  if (v.sats < 0) snprintf(g, sizeof(g), "SAT-- %s", v.fix ? "FIX" : "NOFIX");
  else            snprintf(g, sizeof(g), "SAT%02d %s", v.sats, v.fix ? "FIX" : "NOFIX");
  centerText(g, 74, 2);

  // 4-5 段目: 補足メッセージ
  if (v.msg)  centerText(v.msg, 98, 1);
  if (v.msg2) centerText(v.msg2, 112, 1);

  s_canvas.pushSprite(0, 0);
}

void message(const char* l1, const char* l2, uint16_t bg) {
  s_canvas.fillSprite(bg);
  s_canvas.setTextColor(bg == TFT_RED || bg == TFT_DARKGREY || bg == TFT_BLUE ? TFT_WHITE : TFT_BLACK);
  if (l1) centerText(l1, 40, 2);
  if (l2) centerText(l2, 70, 1);
  s_canvas.pushSprite(0, 0);
}

}  // namespace ui
