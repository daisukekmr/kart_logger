#include "gps.h"
#include "storage.h"
#include <atomic>

// AT6668 GPS ユニット (Grove: 黄=G2, 白=G1)。どちらが受信側かは公式資料から確定できないため自動判別する。
// コマンドは CASIC 接続仕様書 (M5Stack 公式ページのリンク先) による。チェックサムは送信時に計算する。
namespace {

struct PortTry { int rx, tx; uint32_t baud; };
const PortTry TRIES[] = {
  {2, 1, 115200}, {1, 2, 115200},  // 工場出荷値 115200
  {2, 1, 9600},   {1, 2, 9600},    // 念のため
};
constexpr uint32_t DETECT_MS   = 1500;  // 各組み合わせで待つ時間
constexpr uint32_t LINK_TO_MS  = 2000;  // これ以上受信が無ければ「途切れ」
constexpr uint32_t LOST_MS     = 1000;  // 未測位がこれだけ続いたら gps_lost
constexpr uint32_t EPOCH_TO_MS = 150;   // 片方のセンテンスしか来ないときの打ち切り

HardwareSerial& U = Serial1;
char s_port[24] = "searching";
PortTry s_cur = TRIES[0];

std::atomic<uint32_t> s_last_rx_ms{0};
std::atomic<bool> s_fixed{false};
std::atomic<int> s_sats{-1};
std::atomic<int> s_eps{0};
std::atomic<uint32_t> s_drop{0};
QueueHandle_t s_q;

// --- 送信 ---
void sendCmd(const char* body) {
  uint8_t cs = 0;
  for (const char* p = body; *p; p++) cs ^= (uint8_t)*p;
  char buf[80];
  snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, cs);
  U.print(buf);
  U.flush();
  Serial.printf("[gps] send %s", buf);
  delay(50);
}

void configure() {
  sendCmd("PCAS02,100");                          // 10Hz
  sendCmd("PCAS03,1,0,0,0,1,0,0,0,0,0,0,0,0,0");  // GGA と RMC だけ出力
}

// --- 受信・解析 ---
char s_line[128];
int s_len = 0;
uint32_t s_line_t = 0;

bool checksumOk(const char* l) {
  if (l[0] != '$') return false;
  const char* star = strchr(l, '*');
  if (!star || strlen(star) < 3) return false;
  uint8_t cs = 0;
  for (const char* p = l + 1; p < star; p++) cs ^= (uint8_t)*p;
  return cs == (uint8_t)strtol(star + 1, nullptr, 16);
}

// 1 行を読む。完成した行があれば true (s_line, s_line_t に入る)
bool readLine() {
  while (U.available()) {
    char c = (char)U.read();
    if (c == '$') { s_len = 0; s_line_t = millis(); }
    if (c == '\r') continue;
    if (c == '\n') {
      s_line[s_len] = 0;
      bool ok = s_len > 6 && checksumOk(s_line);
      s_len = 0;
      if (ok) return true;
      continue;
    }
    if (s_len < (int)sizeof(s_line) - 1) s_line[s_len++] = c;
    else s_len = 0;
  }
  return false;
}

int split(char* s, char** f, int maxf) {
  char* star = strchr(s, '*');
  if (star) *star = 0;
  int n = 0;
  f[n++] = s;
  for (char* p = s; *p && n < maxf; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
  return n;
}

double nmeaDeg(const char* v, const char* hemi) {
  double x = strtod(v, nullptr);
  int deg = (int)(x / 100);
  double d = deg + (x - deg * 100) / 60.0;
  if (hemi[0] == 'S' || hemi[0] == 'W') d = -d;
  return d;
}

// 組み立て中のエポック
GpsRow cur;
bool cur_active = false, got_gga = false, got_rmc = false;
uint32_t s_emits = 0;  // 出力した行数 (gps タスク内のみで使う)
char cur_time[12] = "";
char last_date[8] = "";  // ddmmyy

void emit() {
  if (!cur_active) return;
  // UTC (ISO 8601, 0.1 秒)
  cur.utc[0] = 0;
  if (strlen(last_date) == 6 && strlen(cur_time) >= 6) {
    int tenth = 0;
    const char* dot = strchr(cur_time, '.');
    if (dot && isdigit((unsigned char)dot[1])) tenth = dot[1] - '0';
    snprintf(cur.utc, sizeof(cur.utc), "20%.2s-%.2s-%.2sT%.2s:%.2s:%.2s.%dZ",
             last_date + 4, last_date + 2, last_date, cur_time, cur_time + 2, cur_time + 4, tenth);
  }
  if (!got_gga) cur.fix = cur.has_pos ? 1 : 0;  // GGA が欠けたときは RMC の状態で代用
  if (xQueueSend(s_q, &cur, 0) != pdTRUE) s_drop++;
  s_emits++;
  cur_active = got_gga = got_rmc = false;

  // 状態とイベント
  static uint32_t nofix_since = 0;
  if (cur.has_sats) s_sats = cur.sats;
  if (cur.fix > 0) {
    nofix_since = 0;
    if (!s_fixed.load()) {
      s_fixed = true;
      char note[24]; snprintf(note, sizeof(note), "sats=%d", cur.has_sats ? cur.sats : 0);
      storage::logEvent(cur.t_ms, "gps_fix", note);
    }
  } else if (s_fixed.load()) {
    if (nofix_since == 0) nofix_since = cur.t_ms;
    if (cur.t_ms - nofix_since >= LOST_MS) {
      s_fixed = false;
      storage::logEvent(cur.t_ms, "gps_lost", "no_fix");
    }
  }
}

void handleSentence(char* line, uint32_t t) {
  char* f[24];
  int n = split(line, f, 24);
  const char* id = f[0] + 1;           // "GNGGA" など (接頭辞 GN/GP/BD/GB/GL/GA を問わない)
  if (strlen(id) != 5) return;
  const char* type = id + 2;
  bool is_gga = !strcmp(type, "GGA"), is_rmc = !strcmp(type, "RMC");
  if (!is_gga && !is_rmc) return;

  const char* tm = n > 1 ? f[1] : "";
  if (cur_active && strcmp(cur_time, tm) != 0) emit();
  if (!cur_active) {
    memset(&cur, 0, sizeof(cur));
    cur.t_ms = t;
    strlcpy(cur_time, tm, sizeof(cur_time));
    cur_active = true;
  }

  if (is_gga && n >= 10) {
    got_gga = true;
    cur.fix = atoi(f[6]);
    if (f[7][0]) { cur.has_sats = true; cur.sats = atoi(f[7]); }
    if (f[8][0]) { cur.has_hdop = true; cur.hdop = strtof(f[8], nullptr); }
    if (cur.fix > 0 && f[2][0] && f[4][0]) {
      cur.has_pos = true; cur.lat = nmeaDeg(f[2], f[3]); cur.lon = nmeaDeg(f[4], f[5]);
    }
    if (cur.fix > 0 && f[9][0]) { cur.has_alt = true; cur.alt_m = strtof(f[9], nullptr); }
  } else if (is_rmc && n >= 10) {
    got_rmc = true;
    bool valid = f[2][0] == 'A';
    if (strlen(f[9]) == 6) strlcpy(last_date, f[9], sizeof(last_date));
    if (valid && f[7][0]) { cur.has_speed = true; cur.speed_kmh = strtof(f[7], nullptr) * 1.852f; }
    if (valid && f[8][0]) { cur.has_course = true; cur.course_deg = strtof(f[8], nullptr); }
    if (valid && !cur.has_pos && f[3][0] && f[5][0]) {
      cur.has_pos = true; cur.lat = nmeaDeg(f[3], f[4]); cur.lon = nmeaDeg(f[5], f[6]);
    }
  }
  if (got_gga && got_rmc) emit();
}

// 接続の向き・速度を探す。見つかれば true
bool detect() {
  for (const PortTry& p : TRIES) {
    U.end();
    U.setRxBufferSize(4096);
    U.begin(p.baud, SERIAL_8N1, p.rx, p.tx);
    // 判別中は受信のみ。向きが逆のとき GPS の送信線へ本体から出力してぶつからないよう、TX ピンを入力に戻す
    pinMode(p.tx, INPUT);
    uint32_t until = millis() + DETECT_MS;
    s_len = 0;
    while ((int32_t)(until - millis()) > 0) {
      if (readLine()) {
        s_cur = p;
        // 向きが確定したので送信線を有効にする。
        // setPins() は「ピン番号が前と同じ」だと何もしないため、上の pinMode(INPUT) で外れた
        // 送信線がつながらないままになる (v1.0.0 の不具合: GPS に設定が届かず 1Hz のまま)。
        // UART を開き直して、送受信の両方を確実につなぐ。
        U.end();
        U.setRxBufferSize(4096);
        U.begin(p.baud, SERIAL_8N1, p.rx, p.tx);
        if (p.baud != 115200) {          // 115200bps に切り替える
          sendCmd("PCAS01,5");
          delay(100);
          U.end();
          U.begin(115200, SERIAL_8N1, p.rx, p.tx);
          s_cur.baud = 115200;
        }
        snprintf(s_port, sizeof(s_port), "RX%d TX%d %lu", s_cur.rx, s_cur.tx, (unsigned long)s_cur.baud);
        Serial.printf("[gps] found %s (at %lu)\n", s_port, (unsigned long)p.baud);
        return true;
      }
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
  strlcpy(s_port, "NO GPS DATA", sizeof(s_port));
  return false;
}

void gpsTask(void*) {
  for (;;) {
    // 1. 接続を探す (見つかるまで繰り返す。記録は別タスクで続いている)
    while (!detect()) vTaskDelay(pdMS_TO_TICKS(1000));
    configure();
    s_last_rx_ms = millis();

    uint32_t sec_start = millis(), last_cfg = millis();
    uint32_t emits_at_sec = s_emits;
    int low_secs = 0;
    for (;;) {
      while (readLine()) {
        s_last_rx_ms = millis();
        handleSentence(s_line, s_line_t);
      }
      uint32_t now = millis();
      if (cur_active && now - cur.t_ms > EPOCH_TO_MS) emit();

      if (now - sec_start >= 1000) {
        sec_start = now;
        int epochs = (int)(s_emits - emits_at_sec);
        emits_at_sec = s_emits;
        s_eps = epochs;
        // 10Hz になっていなければ 5 秒ごとに設定を送り直す
        low_secs = (epochs < 8) ? low_secs + 1 : 0;
        if (low_secs >= 5 && now - last_cfg >= 5000) { configure(); last_cfg = now; low_secs = 0; }
      }
      // 受信が途切れたら、測位も失ったものとして扱い、接続を探し直す
      if (now - s_last_rx_ms.load() > LINK_TO_MS * 3) {
        if (s_fixed.load()) { s_fixed = false; storage::logEvent(now, "gps_lost", "no_data"); }
        s_sats = -1;
        s_eps = 0;
        break;
      }
      if (now - s_last_rx_ms.load() > LINK_TO_MS && s_fixed.load()) {
        s_fixed = false;
        storage::logEvent(now, "gps_lost", "no_data");
      }
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
}

}  // namespace

namespace gps {

void start() {
  s_q = xQueueCreate(128, sizeof(GpsRow));
  xTaskCreatePinnedToCore(gpsTask, "gps", 6144, nullptr, 3, nullptr, 0);
}

bool linkOk() { return s_last_rx_ms.load() != 0 && millis() - s_last_rx_ms.load() <= LINK_TO_MS; }
bool fixed() { return s_fixed.load(); }
int sats() { return s_sats.load(); }
int epochsPerSec() { return s_eps.load(); }
const char* portInfo() { return s_port; }
bool pop(GpsRow& out) { return s_q && xQueueReceive(s_q, &out, 0) == pdTRUE; }
uint32_t dropped() { return s_drop.load(); }

}  // namespace gps
