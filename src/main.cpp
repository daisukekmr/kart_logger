// 段階(0): 書き込み確認用。画面を緑にして "OK" と表示するだけ。
#include <M5Unified.h>

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.fillScreen(TFT_DARKGREEN);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.setTextSize(3);
  M5.Display.setCursor(30, 50);
  M5.Display.print("OK");
  Serial.begin(115200);
}

void loop() {
  M5.update();
  static uint32_t last = 0;
  if (millis() - last > 1000) {
    last = millis();
    Serial.printf("stage0 alive t_ms=%lu\n", (unsigned long)millis());
  }
}
