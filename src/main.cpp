/*
  CYD-OBD: OBD-II gauges and trouble codes on a 2.8" CYD (ESP32-2432S028).

  Talks to a Bluetooth Classic ELM327 adapter plugged into the vehicle's OBD port.
  Built for a 2006 Hummer H3 (J1850 VPW), but the ELM327 auto-detects the protocol,
  so it works on CAN and K-line vehicles too.

  Pages (tabs at the top):
    GAUGES  RPM, speed, coolant, intake air, battery, load, throttle, fuel trims.
            Tap the RPM / speed area to switch between day and night brightness.
    CODES   Read stored + pending trouble codes, check engine light status, clear codes.
    LINK    Adapter details, protocol, readings per second, reconnect, pick a new
            adapter, recalibrate touch.

  First start: touch calibration (5 crosshairs), then a Bluetooth scan to pick the
  adapter (remembered). Hold a finger on the screen while it starts to recalibrate.
*/

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <BluetoothSerial.h>
#include <ELMduino.h>
#include <Preferences.h>
#include "dtc_text.h"

#define FW_VERSION "0.1"

// 2.8" CYD resistive touch (XPT2046 on its own pins, bit-banged)
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33

// RGB LED (active low), kept off
#define LED_R 4
#define LED_G 16
#define LED_B 17

#define BL_PIN 21
#define BL_CHANNEL 0

// Colours
#define C_BG TFT_BLACK
#define C_PANEL 0x18E3   // very dark grey
#define C_EDGE 0x4208    // dark grey
#define C_LABEL 0x9CF3   // light grey
#define C_TEXT TFT_WHITE
#define C_ACCENT 0x05FF  // cyan-blue
#define C_GOOD 0x07E0
#define C_WARN 0xFE60    // amber
#define C_BAD 0xF800

static const int W = 320, H = 240;
static const int TAB_H = 28;

TFT_eSPI tft;
BluetoothSerial SerialBT;
ELM327 elm;
Preferences prefs;

// ------------------------------------------------------------------ state
enum AppState { ST_PICK, ST_CONNECT, ST_INIT, ST_RUN };
enum Page { PG_GAUGES, PG_CODES, PG_LINK };
static AppState state = ST_CONNECT;
static Page page = PG_GAUGES;

static uint8_t adapterMac[6];
static bool haveAdapter = false;
static String adapterName;
static String protoText = "?";
static String elmVersion = "?";
static bool isCan = false;
static bool dimmed = false;

static uint32_t lastEcuOk = 0;      // last successful reading from the vehicle
static bool ecuNoAnswer = false;    // ELM said UNABLE TO CONNECT (key off?)
static uint32_t pollPauseUntil = 0;
static int timeoutsInRow = 0;
static uint32_t okCount = 0, rateWindowStart = 0;
static float readingsPerSec = 0;

// ------------------------------------------------------------------ small UI helpers
struct Btn {
  int x, y, w, h;
};

static bool hit(const Btn &b, int x, int y) {
  return x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h;
}

static void drawButton(const Btn &b, const char *label, uint16_t color) {
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 6, C_PANEL);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 6, color);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_PANEL);
  tft.drawString(label, b.x + b.w / 2, b.y + b.h / 2, 2);
}

// Centred message screen (used while connecting etc.)
static void showMessage(const char *title, const String &l1 = "", const String &l2 = "", uint16_t color = C_ACCENT) {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_BG);
  tft.drawString(title, W / 2, 70, 4);
  tft.setTextColor(C_TEXT, C_BG);
  if (l1.length()) tft.drawString(l1, W / 2, 112, 2);
  if (l2.length()) tft.drawString(l2, W / 2, 134, 2);
}

static void setBacklight() {
  ledcWrite(BL_CHANNEL, dimmed ? 25 : 255);
}

static String macToString(const uint8_t *m) {
  char s[18];
  snprintf(s, sizeof(s), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return s;
}

// Draw a string, cutting it short with ".." if it is wider than maxW pixels.
static void drawFit(String s, int x, int y, int font, int maxW) {
  if (tft.textWidth(s, font) > maxW) {
    while (s.length() > 1 && tft.textWidth(s + "..", font) > maxW) s.remove(s.length() - 1);
    s += "..";
  }
  tft.drawString(s, x, y, font);
}

// ------------------------------------------------------------------ touch (bit-banged XPT2046)
// Same driver and 5-point calibration as CYD-PhotoFrame: panels differ between board
// revisions (axes swapped, skewed), so a fitted transform is stored.
struct RawTouch {
  uint16_t xRaw, yRaw, zRaw;
};
static float touchAff[6];
static bool haveAff = false;

static void xptWrite(uint8_t cmd) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(XPT2046_MOSI, cmd & (1 << i));
    digitalWrite(XPT2046_CLK, LOW);
    delayMicroseconds(5);
    digitalWrite(XPT2046_CLK, HIGH);
    delayMicroseconds(5);
  }
  digitalWrite(XPT2046_MOSI, LOW);
  digitalWrite(XPT2046_CLK, LOW);
}

static uint16_t xptConvert(uint8_t cmd) {
  xptWrite(cmd);
  uint16_t v = 0;
  for (int i = 15; i >= 0; i--) {
    digitalWrite(XPT2046_CLK, HIGH);
    delayMicroseconds(5);
    digitalWrite(XPT2046_CLK, LOW);
    delayMicroseconds(5);
    v |= digitalRead(XPT2046_MISO) << i;
  }
  return v >> 4;
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return a > b ? a : b;
}

static void xptBegin() {
  pinMode(XPT2046_MOSI, OUTPUT);
  pinMode(XPT2046_MISO, INPUT);
  pinMode(XPT2046_CLK, OUTPUT);
  pinMode(XPT2046_CS, OUTPUT);
  digitalWrite(XPT2046_CS, HIGH);
  digitalWrite(XPT2046_CLK, LOW);
}

static bool rawTouched(RawTouch &p) {
  digitalWrite(XPT2046_CS, LOW);
  int z = xptConvert(0xB1) + 4095 - xptConvert(0xC1);
  if (z < 400) {
    digitalWrite(XPT2046_CS, HIGH);
    return false;
  }
  xptConvert(0x91);  // first conversion after a channel change is unreliable
  xptConvert(0xD1);
  uint16_t x[3], y[3];
  for (int k = 0; k < 3; k++) {
    y[k] = xptConvert(0xD1);
    x[k] = xptConvert(0x91);
  }
  xptConvert(0xD0);  // back to power-down
  digitalWrite(XPT2046_CS, HIGH);
  p.xRaw = median3(x[0], x[1], x[2]);
  p.yRaw = median3(y[0], y[1], y[2]);
  p.zRaw = z;
  return true;
}

static bool solve3(const double A[3][3], const double b[3], double out[3]) {
  auto det = [](const double m[3][3]) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  };
  double d = det(A);
  if (fabs(d) < 1e-6) return false;
  for (int c = 0; c < 3; c++) {
    double M[3][3];
    memcpy(M, A, sizeof(M));
    for (int r = 0; r < 3; r++) M[r][c] = b[r];
    out[c] = det(M) / d;
  }
  return true;
}

static bool fitAffine(const double *rx, const double *ry, const double *sx, const double *sy, int n, float out[6], double &rms) {
  double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, (double)n}};
  double bx[3] = {0, 0, 0}, by[3] = {0, 0, 0};
  for (int i = 0; i < n; i++) {
    A[0][0] += rx[i] * rx[i];
    A[0][1] += rx[i] * ry[i];
    A[0][2] += rx[i];
    A[1][1] += ry[i] * ry[i];
    A[1][2] += ry[i];
    bx[0] += rx[i] * sx[i]; bx[1] += ry[i] * sx[i]; bx[2] += sx[i];
    by[0] += rx[i] * sy[i]; by[1] += ry[i] * sy[i]; by[2] += sy[i];
  }
  A[1][0] = A[0][1];
  A[2][0] = A[0][2];
  A[2][1] = A[1][2];
  double px[3], py[3];
  if (!solve3(A, bx, px) || !solve3(A, by, py)) return false;
  double sum = 0;
  for (int i = 0; i < n; i++) {
    double ex = px[0] * rx[i] + px[1] * ry[i] + px[2] - sx[i];
    double ey = py[0] * rx[i] + py[1] * ry[i] + py[2] - sy[i];
    sum += ex * ex + ey * ey;
  }
  rms = sqrt(sum / n);
  for (int k = 0; k < 3; k++) {
    out[k] = (float)px[k];
    out[3 + k] = (float)py[k];
  }
  return true;
}

static void calibrateTouch() {
  const int inset = 30;
  const int tx[5] = {inset, W - inset, W - inset, inset, W / 2};
  const int ty[5] = {inset, inset, H - inset, H - inset, H / 2};
  double rx[5], ry[5], sx[5], sy[5];
  float fit[6];
  double rms = 0;
  bool ok = false;

  showMessage("Touch calibration", "Touch each crosshair as it appears");
  delay(2000);
  RawTouch p;
  for (int attempt = 0; attempt < 3 && !ok; attempt++) {
    for (int i = 0; i < 5; i++) {
      tft.fillScreen(C_BG);
      tft.drawFastHLine(tx[i] - 14, ty[i], 29, TFT_WHITE);
      tft.drawFastVLine(tx[i], ty[i] - 14, 29, TFT_WHITE);
      tft.drawCircle(tx[i], ty[i], 8, C_GOOD);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(C_WARN, C_BG);
      tft.drawString(String("Touch the crosshair ") + (i + 1) + "/5", W / 2, i == 4 ? H / 2 + 36 : H / 2, 2);
      while (rawTouched(p)) delay(10);
      delay(250);
      while (!rawTouched(p)) delay(10);
      double sumX = 0, sumY = 0;
      int n = 0;
      delay(60);
      for (int k = 0; k < 24 && rawTouched(p); k++) {
        sumX += p.xRaw;
        sumY += p.yRaw;
        n++;
        delay(8);
      }
      if (n == 0) { i--; continue; }
      rx[i] = sumX / n; ry[i] = sumY / n;
      sx[i] = tx[i]; sy[i] = ty[i];
    }
    ok = fitAffine(rx, ry, sx, sy, 5, fit, rms) && rms <= 12.0;
    Serial.printf("Touch cal: %s, rms %.1f px\n", ok ? "ok" : "inconsistent", rms);
    if (!ok) {
      showMessage("Taps were not consistent", "Let's try again", "", C_WARN);
      delay(1800);
    }
  }
  while (rawTouched(p)) delay(10);
  if (ok) {
    memcpy(touchAff, fit, sizeof(touchAff));
    haveAff = true;
    prefs.putBytes("aff", touchAff, sizeof(touchAff));
  }
}

static bool touchXY(int &x, int &y) {
  RawTouch p;
  if (!rawTouched(p)) return false;
  if (haveAff) {
    x = lroundf(touchAff[0] * p.xRaw + touchAff[1] * p.yRaw + touchAff[2]);
    y = lroundf(touchAff[3] * p.xRaw + touchAff[4] * p.yRaw + touchAff[5]);
  } else {
    x = map(p.xRaw, 0, 4095, 0, W - 1);
    y = map(p.yRaw, 0, 4095, 0, H - 1);
  }
  x = constrain(x, 0, W - 1);
  y = constrain(y, 0, H - 1);
  return true;
}

// True once per press (on the finger going down).
static bool getTap(int &x, int &y) {
  static uint32_t lastPoll = 0, lastDown = 0;
  static bool isDown = false;
  if (millis() - lastPoll < 20) return false;
  lastPoll = millis();
  int tx, ty;
  bool down = touchXY(tx, ty);
  if (down) lastDown = millis();
  bool nowDown = millis() - lastDown < 150;
  bool tap = down && !isDown;
  isDown = nowDown;
  if (tap) {
    x = tx;
    y = ty;
  }
  return tap;
}

// ------------------------------------------------------------------ live values
enum PidId { P_RPM, P_SPD, P_ECT, P_IAT, P_VOLT, P_LOAD, P_TPS, P_STFT, P_LTFT, P_COUNT };

struct Pid {
  float (*read)();
  float (*conv)(float);
  float value;
  bool valid;
  bool unsupported;
  uint8_t fails;
  uint32_t retryAt;
  bool dirty;
};

static float cToF(float c) { return c * 9.0f / 5.0f + 32.0f; }
static float kphToMph(float k) { return k * 0.621371f; }

static float rdRpm() { return elm.rpm(); }
static float rdSpd() { return (float)elm.kph(); }
static float rdEct() { return elm.engineCoolantTemp(); }
static float rdIat() { return elm.intakeAirTemp(); }
static float rdVolt() { return elm.batteryVoltage(); }
static float rdLoad() { return elm.engineLoad(); }
static float rdTps() { return elm.throttle(); }
static float rdStft() { return elm.shortTermFuelTrimBank_1(); }
static float rdLtft() { return elm.longTermFuelTrimBank_1(); }

static Pid pids[P_COUNT] = {
  {rdRpm, nullptr},   {rdSpd, kphToMph}, {rdEct, cToF},    {rdIat, cToF},    {rdVolt, nullptr},
  {rdLoad, nullptr},  {rdTps, nullptr},  {rdStft, nullptr}, {rdLtft, nullptr},
};
static const PidId COLD[] = {P_ECT, P_VOLT, P_IAT, P_LOAD, P_TPS, P_STFT, P_LTFT};
static const int N_COLD = sizeof(COLD) / sizeof(COLD[0]);

static int curPid = -1;  // PID query in flight, or -1

static void invalidateAll() {
  for (Pid &p : pids) {
    if (p.valid) p.dirty = true;
    p.valid = false;
  }
}

static void resetPids() {
  for (Pid &p : pids) {
    p.valid = false;
    p.unsupported = false;
    p.fails = 0;
    p.dirty = true;
  }
  curPid = -1;
}

static bool usable(int i) {
  Pid &p = pids[i];
  if (p.unsupported && millis() >= p.retryAt) {
    p.unsupported = false;
    p.fails = 0;
  }
  return !p.unsupported;
}

// RPM and speed every other query; the slower values take turns in between.
static int nextPid() {
  static uint8_t slot = 0;
  static uint8_t cold = 0;
  for (int guard = 0; guard < 12; guard++) {
    uint8_t s = slot++ % 4;
    if (s == 0 && usable(P_RPM)) return P_RPM;
    if (s == 2 && usable(P_SPD)) return P_SPD;
    if (s == 1 || s == 3) {
      for (int k = 0; k < N_COLD; k++) {
        int id = COLD[cold++ % N_COLD];
        if (usable(id)) return id;
      }
    }
  }
  return P_VOLT;  // answered by the adapter itself, always works
}

static void enterInit();

// One step of the non-blocking query cycle. Call often.
static void pollStep() {
  if (millis() < pollPauseUntil) return;
  if (curPid < 0) curPid = nextPid();
  Pid &p = pids[curPid];
  float v = p.read();
  int8_t s = elm.nb_rx_state;
  if (s == ELM_GETTING_MSG) return;

  if (s == ELM_SUCCESS) {
    float nv = p.conv ? p.conv(v) : v;
    if (!p.valid || fabsf(nv - p.value) > 0.05f) p.dirty = true;
    p.value = nv;
    p.valid = true;
    p.fails = 0;
    timeoutsInRow = 0;
    if (curPid != P_VOLT) {
      lastEcuOk = millis();
      ecuNoAnswer = false;
    }
    okCount++;
  } else if (s == ELM_NO_DATA) {
    timeoutsInRow = 0;
    if (++p.fails >= 3) {
      p.unsupported = true;
      p.retryAt = millis() + 60000;
      if (p.valid) p.dirty = true;
      p.valid = false;
      Serial.printf("PID %d: no data, skipping for a minute\n", curPid);
    }
  } else if (s == ELM_UNABLE_TO_CONNECT) {
    // Adapter is fine but the vehicle does not answer: usually the key is off.
    ecuNoAnswer = true;
    invalidateAll();
    pollPauseUntil = millis() + 2000;
  } else {
    Serial.printf("PID %d error %d\n", curPid, s);
    if (++timeoutsInRow >= 4) {
      timeoutsInRow = 0;
      curPid = -1;
      invalidateAll();
      enterInit();
      return;
    }
  }
  curPid = -1;
}

// Let a query that is still in flight finish before sending something else.
static void finishPending() {
  uint32_t t = millis();
  while (curPid >= 0 && millis() - t < 8000) pollStep();
  curPid = -1;
}

// ------------------------------------------------------------------ tab bar
static const Btn TABS[3] = {{0, 0, 96, TAB_H}, {96, 0, 96, TAB_H}, {192, 0, 96, TAB_H}};
static const char *TAB_NAMES[3] = {"GAUGES", "CODES", "LINK"};

static void drawTabs() {
  tft.fillRect(0, 0, W, TAB_H, C_BG);
  for (int i = 0; i < 3; i++) {
    bool sel = (int)page == i;
    const Btn &b = TABS[i];
    tft.fillRect(b.x + 1, b.y, b.w - 2, b.h - 2, sel ? C_ACCENT : C_PANEL);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(sel ? TFT_BLACK : C_LABEL, sel ? C_ACCENT : C_PANEL);
    tft.drawString(TAB_NAMES[i], b.x + b.w / 2, b.h / 2 - 1, 2);
  }
  tft.drawFastHLine(0, TAB_H - 1, W, C_EDGE);
}

static uint16_t linkColor() {
  if (!SerialBT.connected()) return C_BAD;
  if (millis() - lastEcuOk < 3000) return C_GOOD;
  return C_WARN;
}

static void drawStatusDot(bool force = false) {
  static uint16_t shown = 0;
  uint16_t c = linkColor();
  if (!force && c == shown) return;
  shown = c;
  tft.fillCircle(304, TAB_H / 2 - 1, 8, c);
}

// ------------------------------------------------------------------ gauges page
struct Tile {
  int x, y;
  const char *label;
};
static const int TILE_W = 100, TILE_H = 52;
static const Tile TILES[6] = {
  {4, 124, "Coolant (F)"}, {110, 124, "Intake air (F)"}, {216, 124, "Battery (V)"},
  {4, 180, "Load (%)"},    {110, 180, "Throttle (%)"},   {216, 180, "Trim S/L (%)"},
};
static const Btn GAUGE_TOP = {0, TAB_H, W, 90};  // tap: day / night brightness

static void drawGaugesStatic() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("RPM", 168, 84, 2);
  tft.drawString("MPH", 312, 84, 2);
  for (const Tile &t : TILES) {
    tft.fillRoundRect(t.x, t.y, TILE_W, TILE_H, 6, C_PANEL);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_LABEL, C_PANEL);
    tft.drawString(t.label, t.x + 6, t.y + 4, 2);
  }
  for (Pid &p : pids) p.dirty = true;
}

static void drawBigNumber(const Pid &p, int rightX, int maxW, int rounding) {
  tft.setTextDatum(TR_DATUM);
  tft.setTextPadding(maxW);
  if (p.valid) {
    long v = lroundf(p.value / rounding) * rounding;
    if (v < 0) v = 0;
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(String(v), rightX, 34, 7);
  } else {
    tft.setTextColor(C_EDGE, C_BG);
    tft.drawString("--", rightX, 34, 7);
  }
  tft.setTextPadding(0);
}

static void drawRpmBar() {
  const int x = 8, y = 104, w = 304, h = 12;
  const float maxRpm = 6000;
  float v = pids[P_RPM].valid ? pids[P_RPM].value : 0;
  int fill = constrain((int)(v / maxRpm * w), 0, w);
  uint16_t c = v < 4500 ? C_GOOD : (v < 5200 ? C_WARN : C_BAD);
  tft.fillRect(x, y, fill, h, c);
  tft.fillRect(x + fill, y, w - fill, h, C_PANEL);
  // 1000 rpm tick marks
  for (int r = 1000; r < 6000; r += 1000) tft.drawFastVLine(x + r * w / 6000, y, h, C_BG);
}

static void drawTileValue(int i, const String &text, uint16_t color) {
  const Tile &t = TILES[i];
  tft.fillRect(t.x + 4, t.y + 22, TILE_W - 8, TILE_H - 26, C_PANEL);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_PANEL);
  tft.drawString(text, t.x + TILE_W / 2, t.y + 35, 4);
}

static void drawSimpleTile(int tile, PidId id, int decimals, uint16_t color) {
  const Pid &p = pids[id];
  if (!p.valid) drawTileValue(tile, "--", C_EDGE);
  else drawTileValue(tile, String(p.value, decimals), color);
}

static String signedInt(float v) {
  long n = lroundf(v);
  return (n > 0 ? "+" : "") + String(n);
}

static void updateGauges() {
  if (pids[P_RPM].dirty) {
    drawBigNumber(pids[P_RPM], 168, 160, 10);
    drawRpmBar();
    pids[P_RPM].dirty = false;
  }
  if (pids[P_SPD].dirty) {
    drawBigNumber(pids[P_SPD], 312, 136, 1);
    pids[P_SPD].dirty = false;
  }
  if (pids[P_ECT].dirty) {
    float v = pids[P_ECT].value;
    drawSimpleTile(0, P_ECT, 0, v >= 230 ? C_BAD : v >= 220 ? C_WARN : v < 140 ? C_ACCENT : C_TEXT);
    pids[P_ECT].dirty = false;
  }
  if (pids[P_IAT].dirty) {
    drawSimpleTile(1, P_IAT, 0, C_TEXT);
    pids[P_IAT].dirty = false;
  }
  if (pids[P_VOLT].dirty) {
    float v = pids[P_VOLT].value;
    drawSimpleTile(2, P_VOLT, 1, (v < 11.8f || v > 15.2f) ? C_BAD : v < 12.2f ? C_WARN : C_TEXT);
    pids[P_VOLT].dirty = false;
  }
  if (pids[P_LOAD].dirty) {
    drawSimpleTile(3, P_LOAD, 0, C_TEXT);
    pids[P_LOAD].dirty = false;
  }
  if (pids[P_TPS].dirty) {
    drawSimpleTile(4, P_TPS, 0, C_TEXT);
    pids[P_TPS].dirty = false;
  }
  if (pids[P_STFT].dirty || pids[P_LTFT].dirty) {
    const Pid &s = pids[P_STFT], &l = pids[P_LTFT];
    if (!s.valid && !l.valid) {
      drawTileValue(5, "--", C_EDGE);
    } else {
      float worst = max(s.valid ? fabsf(s.value) : 0.0f, l.valid ? fabsf(l.value) : 0.0f);
      String txt = (s.valid ? signedInt(s.value) : String("-")) + "/" + (l.valid ? signedInt(l.value) : String("-"));
      drawTileValue(5, txt, worst > 25 ? C_BAD : worst > 15 ? C_WARN : C_TEXT);
    }
    pids[P_STFT].dirty = pids[P_LTFT].dirty = false;
  }
}

// ------------------------------------------------------------------ codes page
struct Dtc {
  char code[6];
  bool pending;
};
static Dtc dtcs[24];
static int dtcCount = 0;
static bool codesRead = false;
static bool codesError = false;
static int milState = -1;  // -1 unknown, 0 off, 1 on
static int milCount = 0;
static bool confirmClear = false;
static String codesNote;

static const Btn BTN_READ = {4, 200, 152, 36};
static const Btn BTN_CLEAR = {164, 200, 152, 36};
static const Btn BTN_CANCEL = {4, 200, 152, 36};
static const Btn BTN_CONFIRM = {164, 200, 152, 36};

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Hex text -> bytes. Returns the number of bytes, or -1 if the text is not hex.
static int hexToBytes(const String &s, uint8_t *out, int maxOut) {
  if (s.length() % 2) return -1;
  int n = 0;
  for (unsigned i = 0; i + 1 < s.length() && n < maxOut; i += 2) {
    int a = hexVal(s[i]), b = hexVal(s[i + 1]);
    if (a < 0 || b < 0) return -1;
    out[n++] = (a << 4) | b;
  }
  return n;
}

static void addDtc(uint8_t a, uint8_t b, bool pending) {
  if (a == 0 && b == 0) return;  // padding
  static const char TYPE[4] = {'P', 'C', 'B', 'U'};
  char code[6];
  snprintf(code, sizeof(code), "%c%d%X%02X", TYPE[a >> 6], (a >> 4) & 3, a & 0x0F, b);
  for (int i = 0; i < dtcCount; i++)
    if (strcmp(dtcs[i].code, code) == 0) return;  // already listed (stored beats pending)
  if (dtcCount >= (int)(sizeof(dtcs) / sizeof(dtcs[0]))) return;
  strcpy(dtcs[dtcCount].code, code);
  dtcs[dtcCount].pending = pending;
  dtcCount++;
}

// Parse a Mode 03 / 07 reply. ELMduino's own parser assumes the CAN layout, so this
// handles both:
//   J1850 / ISO 9141 / KWP: one line per 3 codes, "43 01 33 00 00 00 00" (zero padded)
//   CAN single frame:       "43 01 01 33" (byte 2 = number of codes)
//   CAN multi frame:        "00A" then "0:43 04 ..." "1:..." continuation lines
static void parseDtcReply(const char *payload, uint8_t svc, bool pending) {
  String all(payload);
  all.replace("\n", "");
  String multi;  // joined CAN multi-frame data
  int start = 0;
  while (start <= (int)all.length()) {
    int end = all.indexOf('\r', start);
    if (end < 0) end = all.length();
    String line = all.substring(start, end);
    start = end + 1;
    line.trim();
    if (!line.length()) continue;
    int colon = line.indexOf(':');
    if (colon >= 0) {
      multi += line.substring(colon + 1);
      continue;
    }
    uint8_t b[64];
    int n = hexToBytes(line, b, sizeof(b));
    if (n < 1 || b[0] != svc) continue;
    if (isCan) {
      int cnt = n >= 2 ? b[1] : 0;
      for (int i = 0; i < cnt && 2 + i * 2 + 1 < n; i++) addDtc(b[2 + i * 2], b[3 + i * 2], pending);
    } else {
      for (int i = 1; i + 1 < n; i += 2) addDtc(b[i], b[i + 1], pending);
    }
  }
  if (multi.length()) {
    uint8_t b[128];
    int n = hexToBytes(multi, b, sizeof(b));
    if (n >= 2 && b[0] == svc) {
      int cnt = b[1];
      for (int i = 0; i < cnt && 2 + i * 2 + 1 < n; i++) addDtc(b[2 + i * 2], b[3 + i * 2], pending);
    }
  }
}

static void drawCodesPage();

static void readCodes() {
  tft.fillRect(0, TAB_H, W, 170, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Reading codes...", W / 2, 110, 4);
  finishPending();

  dtcCount = 0;
  milState = -1;
  milCount = 0;
  codesError = false;
  codesNote = "";

  // Mode 01 PID 01: check engine light + number of stored codes (per module)
  int8_t s = elm.sendCommand_Blocking("0101");
  if (s == ELM_SUCCESS) {
    String all(elm.payload);
    int st = 0;
    while (st <= (int)all.length()) {
      int e = all.indexOf('\r', st);
      if (e < 0) e = all.length();
      String line = all.substring(st, e);
      st = e + 1;
      line.trim();
      uint8_t b[16];
      int n = hexToBytes(line, b, sizeof(b));
      if (n >= 3 && b[0] == 0x41 && b[1] == 0x01) {
        if (milState < 0) milState = 0;
        if (b[2] & 0x80) milState = 1;
        milCount += b[2] & 0x7F;
      }
    }
  } else if (s == ELM_UNABLE_TO_CONNECT) {
    codesError = true;
    codesNote = "No answer from the truck. Is the key ON?";
  }

  if (!codesError) {
    s = elm.sendCommand_Blocking("03");
    Serial.printf("03 -> %d '%s'\n", s, elm.payload);
    if (s == ELM_SUCCESS) parseDtcReply(elm.payload, 0x43, false);
    else if (s != ELM_NO_DATA) codesError = true;

    s = elm.sendCommand_Blocking("07");
    Serial.printf("07 -> %d '%s'\n", s, elm.payload);
    if (s == ELM_SUCCESS) parseDtcReply(elm.payload, 0x47, true);
    if (codesError) codesNote = "The adapter did not answer properly. Try again.";
  }
  codesRead = true;
  drawCodesPage();
}

static void clearCodes() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Clearing codes...", W / 2, 110, 4);
  finishPending();
  bool ok = elm.resetDTC();
  confirmClear = false;
  if (ok) {
    delay(500);
    readCodes();  // show what is left
    codesNote = "Codes cleared.";
  } else {
    codesRead = true;
    codesError = true;
    codesNote = "Clear failed. Engine must be OFF, key ON.";
  }
  drawCodesPage();
}

static void drawCodesPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  if (confirmClear) {
    tft.setTextDatum(TC_DATUM);
    tft.setTextColor(C_WARN, C_BG);
    tft.drawString("Clear all trouble codes?", W / 2, 40, 4);
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("Turns off the check engine light and", W / 2, 82, 2);
    tft.drawString("resets the emissions readiness monitors", W / 2, 100, 2);
    tft.drawString("(the truck re-learns them while driving).", W / 2, 118, 2);
    tft.setTextColor(C_WARN, C_BG);
    tft.drawString("Engine OFF, key ON.", W / 2, 150, 2);
    drawButton(BTN_CANCEL, "CANCEL", C_LABEL);
    drawButton(BTN_CONFIRM, "CLEAR CODES", C_BAD);
    return;
  }

  int y = TAB_H + 6;
  tft.setTextDatum(TL_DATUM);
  if (!codesRead) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("Tap READ to check the truck", 8, y + 40, 2);
    tft.drawString("for trouble codes.", 8, y + 58, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Key ON (engine running or not).", 8, y + 90, 2);
  } else {
    if (milState >= 0) {
      tft.setTextColor(milState ? C_BAD : C_GOOD, C_BG);
      tft.drawString(milState ? "Check engine light: ON" : "Check engine light: OFF", 8, y, 2);
    } else {
      tft.setTextColor(C_LABEL, C_BG);
      tft.drawString("Check engine light: unknown", 8, y, 2);
    }
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(String(dtcCount) + (dtcCount == 1 ? " code" : " codes"), W - 8, y, 2);
    tft.setTextDatum(TL_DATUM);
    y += 24;
    if (codesNote.length()) {
      tft.setTextColor(codesError ? C_WARN : C_GOOD, C_BG);
      drawFit(codesNote, 8, y, 2, W - 16);
      y += 22;
    }
    if (dtcCount == 0 && !codesError) {
      tft.setTextColor(C_GOOD, C_BG);
      tft.drawString("No trouble codes", W / 2 - tft.textWidth("No trouble codes", 4) / 2, y + 20, 4);
    }
    int maxRows = (BTN_READ.y - 4 - y) / 22;
    for (int i = 0; i < dtcCount && i < maxRows; i++) {
      bool last = (i == maxRows - 1) && dtcCount > maxRows;
      if (last) {
        tft.setTextColor(C_LABEL, C_BG);
        tft.drawString(String("+") + (dtcCount - i) + " more (see serial log)", 8, y, 2);
        break;
      }
      tft.setTextColor(dtcs[i].pending ? C_WARN : C_BAD, C_BG);
      tft.drawString(dtcs[i].code, 8, y, 2);
      tft.setTextColor(C_TEXT, C_BG);
      String d = dtcDescription(dtcs[i].code);
      if (dtcs[i].pending) d = "(pending) " + d;
      drawFit(d, 62, y, 2, W - 70);
      y += 22;
    }
  }
  drawButton(BTN_READ, "READ CODES", C_ACCENT);
  drawButton(BTN_CLEAR, "CLEAR CODES", C_WARN);
}

// ------------------------------------------------------------------ link page
static const Btn BTN_RECONNECT = {4, 200, 100, 36};
static const Btn BTN_NEWADAPTER = {110, 200, 100, 36};
static const Btn BTN_TOUCHCAL = {216, 200, 100, 36};

static void drawLinkRow(int row, const char *label, const String &value, uint16_t color = C_TEXT) {
  int y = TAB_H + 8 + row * 22;
  tft.fillRect(0, y, W, 20, C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(label, 8, y, 2);
  tft.setTextColor(color, C_BG);
  drawFit(value, 110, y, 2, W - 118);
}

static void updateLinkDynamic() {
  String st;
  uint16_t c = linkColor();
  if (!SerialBT.connected()) st = "Bluetooth disconnected";
  else if (c == C_GOOD) st = "Reading data";
  else if (ecuNoAnswer) st = "No answer (key off?)";
  else st = "Waiting for the truck";
  drawLinkRow(2, "Status", st, c);
  drawLinkRow(5, "Readings/sec", String(readingsPerSec, 1));
  const Pid &v = pids[P_VOLT];
  drawLinkRow(6, "Battery", v.valid ? String(v.value, 1) + " V" : String("--"));
}

static void drawLinkPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  drawLinkRow(0, "Adapter", adapterName.length() ? adapterName : String("(no name)"));
  drawLinkRow(1, "Address", macToString(adapterMac));
  drawLinkRow(3, "Protocol", protoText);
  drawLinkRow(4, "ELM version", elmVersion);
  updateLinkDynamic();
  tft.setTextDatum(BR_DATUM);
  tft.setTextColor(C_EDGE, C_BG);
  tft.drawString("CYD-OBD v" FW_VERSION, W - 6, 196, 1);
  drawButton(BTN_RECONNECT, "RECONNECT", C_ACCENT);
  drawButton(BTN_NEWADAPTER, "NEW ADAPTER", C_WARN);
  drawButton(BTN_TOUCHCAL, "TOUCH CAL", C_LABEL);
}

// ------------------------------------------------------------------ page switching
static void drawPage() {
  drawTabs();
  drawStatusDot(true);
  if (page == PG_GAUGES) drawGaugesStatic();
  else if (page == PG_CODES) drawCodesPage();
  else drawLinkPage();
}

// ------------------------------------------------------------------ adapter picking
struct Found {
  String name;
  uint8_t mac[6];
};
static Found found[5];
static int foundCount = 0;
static const Btn BTN_RESCAN = {60, 200, 200, 36};

static bool looksLikeObd(String n) {
  n.toUpperCase();
  return n.indexOf("OBD") >= 0 || n.indexOf("ELM") >= 0 || n.indexOf("V-LINK") >= 0 || n.indexOf("VLINK") >= 0 ||
         n.indexOf("VGATE") >= 0 || n.indexOf("KONNWEI") >= 0 || n.indexOf("ICAR") >= 0 || n.indexOf("CAR") >= 0;
}

static void drawPickList() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Pick your OBD adapter", W / 2, 6, 4);
  if (foundCount == 0) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("No Bluetooth adapters found.", W / 2, 70, 2);
    tft.drawString("Plug the ELM327 into the OBD port,", W / 2, 96, 2);
    tft.drawString("turn the key ON, then scan again.", W / 2, 114, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("(Unpair it from your phone if it", W / 2, 146, 2);
    tft.drawString("is connected there.)", W / 2, 164, 2);
  }
  for (int i = 0; i < foundCount; i++) {
    int y = 40 + i * 31;
    bool obd = looksLikeObd(found[i].name);
    tft.fillRoundRect(8, y, W - 16, 28, 5, C_PANEL);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(obd ? C_GOOD : C_TEXT, C_PANEL);
    drawFit(found[i].name.length() ? found[i].name : String("(no name)"), 16, y + 14, 2, 150);
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(C_LABEL, C_PANEL);
    tft.drawString(macToString(found[i].mac), W - 16, y + 14, 2);
  }
  drawButton(BTN_RESCAN, "SCAN AGAIN", C_ACCENT);
}

static void useAdapter(const Found &f) {
  memcpy(adapterMac, f.mac, 6);
  adapterName = f.name;
  haveAdapter = true;
  prefs.putBytes("mac", adapterMac, 6);
  prefs.putString("name", adapterName);
  state = ST_CONNECT;
}

static void scanAdapters() {
  showMessage("Scanning for adapters", "Looking for Bluetooth devices (10 s)...", "Key ON so the adapter has power.");
  if (SerialBT.connected()) SerialBT.disconnect();
  foundCount = 0;
  BTScanResults *r = SerialBT.discover(10240);
  int nObd = 0, obdIdx = -1;
  if (r) {
    for (int i = 0; i < r->getCount() && foundCount < 5; i++) {
      BTAdvertisedDevice *d = r->getDevice(i);
      Found &f = found[foundCount];
      f.name = d->haveName() ? String(d->getName().c_str()) : String("");
      memcpy(f.mac, *d->getAddress().getNative(), 6);
      Serial.printf("Found %s %s\n", f.name.c_str(), macToString(f.mac).c_str());
      if (looksLikeObd(f.name)) {
        nObd++;
        obdIdx = foundCount;
      }
      foundCount++;
    }
  }
  SerialBT.discoverClear();
  if (nObd == 1) {  // exactly one adapter-looking device: use it straight away
    useAdapter(found[obdIdx]);
    return;
  }
  drawPickList();
}

static void enterPick() {
  state = ST_PICK;
  scanAdapters();
}

// ------------------------------------------------------------------ connecting
static const Btn BTN_RETRY = {4, 196, 152, 40};
static const Btn BTN_PICK = {164, 196, 152, 40};
static uint32_t nextAttempt = 0;
static int connectTries = 0;

static void showConnectProblem(const char *title, const String &l1, const String &l2) {
  showMessage(title, l1, l2, C_WARN);
  drawButton(BTN_RETRY, "RETRY NOW", C_ACCENT);
  drawButton(BTN_PICK, "NEW ADAPTER", C_WARN);
}

static void enterInit() {
  state = ST_INIT;
  nextAttempt = 0;
}

static void tryConnect() {
  showMessage("Connecting", adapterName.length() ? adapterName : macToString(adapterMac), "Bluetooth...");
  // Most ELM327 clones use PIN 1234, a few 0000: alternate between them.
  SerialBT.setPin((connectTries % 2) ? "0000" : "1234");
  connectTries++;
  bool ok = SerialBT.connect(adapterMac);
  if (ok) {
    Serial.println("Bluetooth connected");
    connectTries = 0;
    enterInit();
  } else {
    Serial.println("Bluetooth connect failed");
    showConnectProblem("Can't reach adapter", "Is it plugged in, key ON, and not", "connected to your phone? Retrying...");
    nextAttempt = millis() + 8000;
  }
}

static String askElm(const char *cmd) {
  if (elm.sendCommand_Blocking(cmd) != ELM_SUCCESS) return "?";
  String s(elm.payload);
  s.replace("\r", " ");
  s.trim();
  return s;
}

static const char *protocolName(char c) {
  switch (c) {
    case '1': return "SAE J1850 PWM";
    case '2': return "SAE J1850 VPW";
    case '3': return "ISO 9141-2";
    case '4': return "ISO 14230 KWP (5 baud)";
    case '5': return "ISO 14230 KWP (fast)";
    case '6': return "CAN 11 bit 500k";
    case '7': return "CAN 29 bit 500k";
    case '8': return "CAN 11 bit 250k";
    case '9': return "CAN 29 bit 250k";
    case 'A': return "SAE J1939 CAN";
  }
  return "Unknown";
}

static void tryInit() {
  if (!SerialBT.connected()) {
    state = ST_CONNECT;
    nextAttempt = 0;
    return;
  }
  showMessage("Talking to the truck", "Finding the OBD protocol...", "(can take up to 30 s the first time)");
  // payload of 256 chars: room for multi-line trouble code replies
  if (!elm.begin(SerialBT, false, 4000, '0', 256)) {
    Serial.println("ELM init failed");
    showConnectProblem("No answer from truck", "Adapter is connected. Turn the key ON", "(engine running is best). Retrying...");
    nextAttempt = millis() + 6000;
    return;
  }
  elmVersion = askElm("ATI");
  String dpn = askElm("ATDPN");  // e.g. "A2": auto-detected, protocol 2
  char pc = dpn.length() ? dpn[dpn.length() - 1] : '?';
  isCan = pc >= '6' && pc <= '9';
  protoText = String(protocolName(pc));
  Serial.printf("ELM %s, protocol %s (%s)\n", elmVersion.c_str(), dpn.c_str(), protoText.c_str());
  resetPids();
  lastEcuOk = millis();
  ecuNoAnswer = false;
  timeoutsInRow = 0;
  state = ST_RUN;
  drawPage();
}

// ------------------------------------------------------------------ touch dispatch
static void handleTap(int x, int y) {
  Serial.printf("Tap %d,%d\n", x, y);
  switch (state) {
    case ST_PICK:
      if (hit(BTN_RESCAN, x, y)) {
        scanAdapters();
        return;
      }
      for (int i = 0; i < foundCount; i++) {
        Btn row = {8, 40 + i * 31, W - 16, 28};
        if (hit(row, x, y)) {
          useAdapter(found[i]);
          return;
        }
      }
      return;

    case ST_CONNECT:
    case ST_INIT:
      if (hit(BTN_RETRY, x, y)) nextAttempt = 0;
      else if (hit(BTN_PICK, x, y)) enterPick();
      return;

    case ST_RUN:
      break;
  }

  for (int i = 0; i < 3; i++) {
    if (hit(TABS[i], x, y)) {
      if ((int)page != i) {
        page = (Page)i;
        confirmClear = false;
        drawPage();
      }
      return;
    }
  }

  if (page == PG_GAUGES) {
    if (hit(GAUGE_TOP, x, y)) {
      dimmed = !dimmed;
      prefs.putBool("dim", dimmed);
      setBacklight();
    }
  } else if (page == PG_CODES) {
    if (confirmClear) {
      if (hit(BTN_CONFIRM, x, y)) clearCodes();
      else if (hit(BTN_CANCEL, x, y)) {
        confirmClear = false;
        drawCodesPage();
      }
    } else if (hit(BTN_READ, x, y)) {
      readCodes();
    } else if (hit(BTN_CLEAR, x, y)) {
      confirmClear = true;
      drawCodesPage();
    }
  } else if (page == PG_LINK) {
    if (hit(BTN_RECONNECT, x, y)) {
      finishPending();
      SerialBT.disconnect();
      state = ST_CONNECT;
      nextAttempt = 0;
    } else if (hit(BTN_NEWADAPTER, x, y)) {
      finishPending();
      enterPick();
    } else if (hit(BTN_TOUCHCAL, x, y)) {
      calibrateTouch();
      drawPage();
    }
  }
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
  Serial.println("\nCYD-OBD v" FW_VERSION);

  for (int p : {LED_R, LED_G, LED_B}) {
    pinMode(p, OUTPUT);
    digitalWrite(p, HIGH);
  }

  tft.init();
  tft.setRotation(1);  // landscape, USB on the right
  tft.fillScreen(C_BG);
  ledcSetup(BL_CHANNEL, 5000, 8);
  ledcAttachPin(BL_PIN, BL_CHANNEL);

  prefs.begin("cydobd", false);
  dimmed = prefs.getBool("dim", false);
  setBacklight();

  xptBegin();
  haveAff = prefs.getBytes("aff", touchAff, sizeof(touchAff)) == sizeof(touchAff);

  showMessage("CYD-OBD", "OBD-II gauges  v" FW_VERSION, "Hold the screen now to recalibrate touch");
  bool held = true;
  for (int i = 0; i < 15; i++) {  // 1.5 s
    RawTouch p;
    if (!rawTouched(p)) held = false;
    delay(100);
  }
  if (!haveAff || held) calibrateTouch();

  haveAdapter = prefs.getBytes("mac", adapterMac, 6) == 6;
  adapterName = prefs.getString("name", "");

  if (!SerialBT.begin("CYD-OBD", true)) {
    showMessage("Bluetooth failed", "Could not start Bluetooth", "", C_BAD);
    while (true) delay(1000);
  }

  if (haveAdapter) {
    state = ST_CONNECT;
    nextAttempt = 0;
  } else {
    enterPick();
  }
}

void loop() {
  int x, y;
  if (getTap(x, y)) handleTap(x, y);

  switch (state) {
    case ST_PICK:
      break;
    case ST_CONNECT:
      if (millis() >= nextAttempt) tryConnect();
      break;
    case ST_INIT:
      if (millis() >= nextAttempt) tryInit();
      break;
    case ST_RUN: {
      if (!SerialBT.connected()) {
        Serial.println("Bluetooth link lost");
        curPid = -1;
        invalidateAll();
        state = ST_CONNECT;
        nextAttempt = millis() + 1000;
        showMessage("Link lost", "Reconnecting to the adapter...", "", C_WARN);
        break;
      }
      pollStep();
      if (state != ST_RUN) break;  // pollStep may have dropped back to init

      if (millis() - rateWindowStart >= 2000) {
        readingsPerSec = okCount * 1000.0f / (millis() - rateWindowStart);
        okCount = 0;
        rateWindowStart = millis();
        if (page == PG_LINK) updateLinkDynamic();
      }

      static uint32_t lastDot = 0;
      if (millis() - lastDot > 500) {
        lastDot = millis();
        drawStatusDot();
        // nothing from the truck for a while: blank the gauges instead of showing stale values
        if (millis() - lastEcuOk > 5000) {
          for (int i = 0; i < P_COUNT; i++)
            if (i != P_VOLT && pids[i].valid) {
              pids[i].valid = false;
              pids[i].dirty = true;
            }
        }
      }
      if (page == PG_GAUGES) updateGauges();
      break;
    }
  }
  delay(1);
}
