/*
  CYD-OBD: OBD-II gauges and trouble codes on a 2.8" CYD (ESP32-2432S028).

  Talks to a Bluetooth Classic ELM327 adapter plugged into the vehicle's OBD port.
  Built for a 2006 Hummer H3 (J1850 VPW) and a 2011 Chevy Silverado (CAN). The vehicle
  is detected from its VIN (or, if the VIN can't be read, from the protocol), and the
  ELM327 auto-detects the protocol, so other vehicles work too with a generic profile.

  Pages (tabs at the top):
    GAUGES  RPM, speed, coolant, intake air, battery, load, throttle, fuel trims.
            Tap the RPM / speed area to switch between day and night brightness.
    MORE    Bank 2 fuel trims (V8), transmission temp (GM CAN trucks, experimental),
            timing advance, MAF, manifold pressure, fuel level.
    CODES   Read stored + pending trouble codes, check engine light status, clear codes.
    LINK    Vehicle, VIN, adapter details, protocol, readings per second, reconnect,
            pick a new adapter, recalibrate touch.

  First start: touch calibration (5 crosshairs), then a Bluetooth scan to pick the
  adapter (remembered). Hold a finger on the screen while it starts to recalibrate.
*/

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <BluetoothSerial.h>
#include <ELMduino.h>
#include <Preferences.h>
#include "dtc_text.h"

#define FW_VERSION "0.4"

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

#define BL_PIN TFT_BL  // 21 on the 2.8" boards, 27 on the 3.5"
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
enum Page { PG_GAUGES, PG_MORE, PG_CODES, PG_LINK };
static AppState state = ST_CONNECT;
static Page page = PG_GAUGES;

// ------------------------------------------------------------------ vehicle profiles
struct Profile {
  const char *id;     // short tag for saved history when the VIN is unknown
  const char *name;
  uint8_t banks;      // 1 = inline engine (no bank 2 trims to ask for)
  bool gmTransTemp;   // GM CAN trucks: transmission temp via Mode 22 from the TCM
};
static const Profile PROF_H3 = {"H3", "Hummer H3", 1, false};
static const Profile PROF_SILVERADO = {"SILV", "Silverado", 2, true};
static const Profile PROF_GENERIC = {"GEN", "Vehicle", 2, false};
static const Profile *profile = &PROF_GENERIC;
static String vin;          // empty if the vehicle did not report one
static int vinYear = 0;
static String detectedBy;   // "VIN" or "protocol"
static int codeAlert = 0;   // last code read: 0 none, 1 pending only, 2 stored codes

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

#ifdef TOUCH_CS
// 3.5" board: touch shares the display's SPI bus, so TFT_eSPI reads it (a bit-banged
// driver would take over the display's pins). Raw 12-bit values go through the same
// 5-point calibration as the 2.8" boards.
static void xptBegin() {}

static bool rawTouched(RawTouch &p) {
  uint16_t z = tft.getTouchRawZ();
  if (z < 350) return false;
  uint16_t x, y;
  tft.getTouchRaw(&x, &y);
  p.xRaw = x;
  p.yRaw = y;
  p.zRaw = z;
  return true;
}
#else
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
#endif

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
enum PidId {
  P_RPM, P_SPD, P_ECT, P_IAT, P_VOLT, P_LOAD, P_TPS, P_STFT, P_LTFT,             // GAUGES page
  P_STFT2, P_LTFT2, P_TIMING, P_MAF, P_MAP, P_FUEL, P_TRANS,                     // MORE page
  P_COUNT
};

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
static float rdStft2() { return elm.shortTermFuelTrimBank_2(); }
static float rdLtft2() { return elm.longTermFuelTrimBank_2(); }
static float rdTiming() { return elm.timingAdvance(); }
static float rdMaf() { return elm.mafRate(); }
static float rdMap() { return (float)elm.manifoldPressure(); }
static float rdFuel() { return elm.fuelLevel(); }

// P_TRANS has no reader: it is a blocking GM-specific request (see readGmTransTemp).
static Pid pids[P_COUNT] = {
  {rdRpm, nullptr},    {rdSpd, kphToMph},   {rdEct, cToF},       {rdIat, cToF},     {rdVolt, nullptr},
  {rdLoad, nullptr},   {rdTps, nullptr},    {rdStft, nullptr},   {rdLtft, nullptr},
  {rdStft2, nullptr},  {rdLtft2, nullptr},  {rdTiming, nullptr}, {rdMaf, nullptr},  {rdMap, nullptr},
  {rdFuel, nullptr},   {nullptr, nullptr},
};
static const PidId COLD[] = {P_ECT, P_VOLT, P_IAT, P_LOAD, P_TPS, P_STFT, P_LTFT};
static const int N_COLD = sizeof(COLD) / sizeof(COLD[0]);
static const PidId MORE_LIST[] = {P_STFT2, P_LTFT2, P_TIMING, P_MAF, P_MAP, P_FUEL, P_VOLT};
static const int N_MORE = sizeof(MORE_LIST) / sizeof(MORE_LIST[0]);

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
  if (!p.read) return false;
  if ((i == P_STFT2 || i == P_LTFT2) && profile->banks < 2) return false;
  if (p.unsupported && millis() >= p.retryAt) {
    p.unsupported = false;
    p.fails = 0;
  }
  return !p.unsupported;
}

static bool usableTrans() {
  Pid &p = pids[P_TRANS];
  if (p.unsupported && millis() >= p.retryAt) {
    p.unsupported = false;
    p.fails = 0;
  }
  return !p.unsupported;
}

// RPM and speed every other query; the slower values take turns in between.
// On the MORE page only that page's values (plus battery) are asked for.
static int nextPid() {
  static uint8_t slot = 0;
  static uint8_t cold = 0;
  static uint8_t more = 0;
  if (page == PG_MORE) {
    for (int k = 0; k < N_MORE; k++) {
      int id = MORE_LIST[more++ % N_MORE];
      if (usable(id)) return id;
    }
    return P_VOLT;
  }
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
static void readGmTransTemp();
static uint32_t nextTransAt = 0;

// One step of the non-blocking query cycle. Call often.
static void pollStep() {
  if (millis() < pollPauseUntil) return;
  // Between normal queries, every 2 s on the MORE page: GM transmission temp (blocking).
  if (curPid < 0 && page == PG_MORE && profile->gmTransTemp && millis() >= nextTransAt && usableTrans()) {
    nextTransAt = millis() + 2000;
    readGmTransTemp();
    return;
  }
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
static const int N_TABS = 4;
static const Btn TABS[N_TABS] = {{0, 0, 72, TAB_H}, {72, 0, 72, TAB_H}, {144, 0, 72, TAB_H}, {216, 0, 72, TAB_H}};
static const char *TAB_NAMES[N_TABS] = {"GAUGES", "MORE", "CODES", "LINK"};

static void drawTabs() {
  tft.fillRect(0, 0, W, TAB_H, C_BG);
  for (int i = 0; i < N_TABS; i++) {
    bool sel = (int)page == i;
    const Btn &b = TABS[i];
    tft.fillRect(b.x + 1, b.y, b.w - 2, b.h - 2, sel ? C_ACCENT : C_PANEL);
    tft.setTextDatum(MC_DATUM);
    // the CODES tab turns red (stored codes) or amber (pending only) when there are codes
    uint16_t fg = sel ? TFT_BLACK : C_LABEL;
    if (i == PG_CODES && codeAlert) fg = codeAlert == 2 ? C_BAD : C_WARN;
    tft.setTextColor(fg, sel ? C_ACCENT : C_PANEL);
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

static void drawTileFrame(const Tile &t) {
  tft.fillRoundRect(t.x, t.y, TILE_W, TILE_H, 6, C_PANEL);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_PANEL);
  tft.drawString(t.label, t.x + 6, t.y + 4, 2);
}

static void drawGaugesStatic() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("RPM", 168, 84, 2);
  tft.drawString("MPH", 312, 84, 2);
  for (const Tile &t : TILES) drawTileFrame(t);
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

static void drawTileValue(const Tile &t, const String &text, uint16_t color) {
  tft.fillRect(t.x + 4, t.y + 22, TILE_W - 8, TILE_H - 26, C_PANEL);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_PANEL);
  tft.drawString(text, t.x + TILE_W / 2, t.y + 35, 4);
}

static void drawSimpleTile(const Tile &tile, PidId id, int decimals, uint16_t color) {
  const Pid &p = pids[id];
  if (!p.valid) drawTileValue(tile, "--", C_EDGE);
  else drawTileValue(tile, String(p.value, decimals), color);
}

static String signedInt(float v) {
  long n = lroundf(v);
  return (n > 0 ? "+" : "") + String(n);
}

// Short / long term fuel trim pair, e.g. "+2/-5"
static void drawTrimTile(const Tile &tile, PidId sid, PidId lid) {
  const Pid &s = pids[sid], &l = pids[lid];
  if (!s.valid && !l.valid) {
    drawTileValue(tile, "--", C_EDGE);
  } else {
    float worst = max(s.valid ? fabsf(s.value) : 0.0f, l.valid ? fabsf(l.value) : 0.0f);
    String txt = (s.valid ? signedInt(s.value) : String("-")) + "/" + (l.valid ? signedInt(l.value) : String("-"));
    drawTileValue(tile, txt, worst > 25 ? C_BAD : worst > 15 ? C_WARN : C_TEXT);
  }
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
    drawSimpleTile(TILES[0], P_ECT, 0, v >= 230 ? C_BAD : v >= 220 ? C_WARN : v < 140 ? C_ACCENT : C_TEXT);
    pids[P_ECT].dirty = false;
  }
  if (pids[P_IAT].dirty) {
    drawSimpleTile(TILES[1], P_IAT, 0, C_TEXT);
    pids[P_IAT].dirty = false;
  }
  if (pids[P_VOLT].dirty) {
    float v = pids[P_VOLT].value;
    drawSimpleTile(TILES[2], P_VOLT, 1, (v < 11.8f || v > 15.2f) ? C_BAD : v < 12.2f ? C_WARN : C_TEXT);
    pids[P_VOLT].dirty = false;
  }
  if (pids[P_LOAD].dirty) {
    drawSimpleTile(TILES[3], P_LOAD, 0, C_TEXT);
    pids[P_LOAD].dirty = false;
  }
  if (pids[P_TPS].dirty) {
    drawSimpleTile(TILES[4], P_TPS, 0, C_TEXT);
    pids[P_TPS].dirty = false;
  }
  if (pids[P_STFT].dirty || pids[P_LTFT].dirty) {
    drawTrimTile(TILES[5], P_STFT, P_LTFT);
    pids[P_STFT].dirty = pids[P_LTFT].dirty = false;
  }
}

// ------------------------------------------------------------------ MORE page
static const Tile MORE_TILES[6] = {
  {4, 40, "B2 trim S/L (%)"}, {110, 40, "Trans (F)"},     {216, 40, "Timing (deg)"},
  {4, 100, "MAF (g/s)"},      {110, 100, "Manifold kPa"}, {216, 100, "Fuel level %"},
};

static void drawMoreStatic() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  for (const Tile &t : MORE_TILES) drawTileFrame(t);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  int y = 164;
  tft.drawString(String(profile->name) + (vinYear ? String(" ") + vinYear : String("")) + " (by " + detectedBy + ")", 8, y, 2);
  tft.setTextColor(C_EDGE, C_BG);
  if (profile->banks < 2) tft.drawString("Inline engine: no bank 2.", 8, y + 20, 2);
  if (profile->gmTransTemp) tft.drawString("Trans temp is GM-specific (experimental).", 8, y + 40, 2);
  else tft.drawString("Trans temp: GM CAN trucks only.", 8, y + 40, 2);
  for (Pid &p : pids) p.dirty = true;
}

static void updateMore() {
  if (pids[P_STFT2].dirty || pids[P_LTFT2].dirty) {
    if (profile->banks < 2) drawTileValue(MORE_TILES[0], "n/a", C_EDGE);
    else drawTrimTile(MORE_TILES[0], P_STFT2, P_LTFT2);
    pids[P_STFT2].dirty = pids[P_LTFT2].dirty = false;
  }
  if (pids[P_TRANS].dirty) {
    float v = pids[P_TRANS].value;
    if (!profile->gmTransTemp) drawTileValue(MORE_TILES[1], "n/a", C_EDGE);
    else drawSimpleTile(MORE_TILES[1], P_TRANS, 0, v >= 240 ? C_BAD : v >= 210 ? C_WARN : C_TEXT);
    pids[P_TRANS].dirty = false;
  }
  if (pids[P_TIMING].dirty) {
    drawSimpleTile(MORE_TILES[2], P_TIMING, 0, C_TEXT);
    pids[P_TIMING].dirty = false;
  }
  if (pids[P_MAF].dirty) {
    drawSimpleTile(MORE_TILES[3], P_MAF, 1, C_TEXT);
    pids[P_MAF].dirty = false;
  }
  if (pids[P_MAP].dirty) {
    drawSimpleTile(MORE_TILES[4], P_MAP, 0, C_TEXT);
    pids[P_MAP].dirty = false;
  }
  if (pids[P_FUEL].dirty) {
    float v = pids[P_FUEL].value;
    drawSimpleTile(MORE_TILES[5], P_FUEL, 0, v < 10 ? C_BAD : v < 20 ? C_WARN : C_TEXT);
    pids[P_FUEL].dirty = false;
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
static String codesNote;

// CODES page views
enum CodesView { CV_CURRENT, CV_HISTORY, CV_DETAIL, CV_CONFIRM_CLEAR, CV_CONFIRM_ERASE };
static CodesView codesView = CV_CURRENT;
static CodesView detailBack = CV_CURRENT;  // where BACK goes from the detail view
static char detailCode[6];
static int histPage = 0;

// Tappable code rows of the list currently on screen
static const int ROW_H = 21;
static const int MAX_ROWS = 8;
static char rowCode[MAX_ROWS][6];
static int rowTop[MAX_ROWS];
static int rowCount = 0;

// Three buttons along the bottom (CODES and LINK pages), and the two-button confirm row
static const Btn B3[3] = {{4, 200, 100, 36}, {110, 200, 100, 36}, {216, 200, 100, 36}};
static const Btn BTN_CANCEL = {4, 200, 152, 36};
static const Btn BTN_CONFIRM = {164, 200, 152, 36};

// ------------------------------------------------------------------ saved code history
// Kept in NVS (survives power-off). One entry per vehicle + code. There is no clock, so
// times are "drives": a drive is one power-up during which the vehicle answered.
struct FreezeFrame {
  uint8_t valid;
  uint8_t mph;
  uint8_t load;
  int8_t stft, ltft;
  uint16_t rpm;
  int16_t coolF, iatF;
};

struct HistEntry {
  char code[6];
  char veh[9];            // last 8 VIN characters, or the profile id
  uint8_t flags;          // HF_* below
  uint16_t firstDrive, lastDrive, drives, clearedDrive;
  FreezeFrame ff;
};
static const uint8_t HF_STORED = 1, HF_PENDING = 2, HF_CLEARED = 4;
static const int HIST_MAX = 40;
static const uint8_t HIST_VERSION = 1;
static HistEntry hist[HIST_MAX];
static int histCount = 0;
static String vehTag;
static uint16_t currentDrive = 0;
static String driveCountedFor;  // vehicle whose drive counter was bumped this power-up

static void histLoad() {
  histCount = 0;
  if (prefs.getUChar("histv", 0) != HIST_VERSION) return;
  size_t len = prefs.getBytesLength("hist");
  if (len == 0 || len % sizeof(HistEntry) || len > sizeof(hist)) return;
  prefs.getBytes("hist", hist, len);
  histCount = len / sizeof(HistEntry);
}

static void histSave() {
  prefs.putUChar("histv", HIST_VERSION);
  if (histCount == 0) prefs.remove("hist");
  else prefs.putBytes("hist", hist, histCount * sizeof(HistEntry));
}

static HistEntry *histFind(const char *code) {
  for (int i = 0; i < histCount; i++)
    if (vehTag == hist[i].veh && strcmp(hist[i].code, code) == 0) return &hist[i];
  return nullptr;
}

// Count this power-up as a new drive for the vehicle (once per power-up).
static void histStartDrive() {
  vehTag = vin.length() == 17 ? vin.substring(9) : String(profile->id);
  if (driveCountedFor == vehTag) return;
  String key = "dv_" + vehTag;
  currentDrive = prefs.getUShort(key.c_str(), 0) + 1;
  prefs.putUShort(key.c_str(), currentDrive);
  driveCountedFor = vehTag;
  Serial.printf("Vehicle %s, drive %u\n", vehTag.c_str(), currentDrive);
}

static void histRecord(const char *code, bool pending, const FreezeFrame *ff) {
  HistEntry *e = histFind(code);
  if (!e) {
    if (histCount >= HIST_MAX) {  // full: drop the entry seen longest ago
      int old = 0;
      for (int i = 1; i < histCount; i++)
        if (hist[i].lastDrive < hist[old].lastDrive) old = i;
      hist[old] = hist[--histCount];
    }
    e = &hist[histCount++];
    memset(e, 0, sizeof(*e));
    strlcpy(e->code, code, sizeof(e->code));
    strlcpy(e->veh, vehTag.c_str(), sizeof(e->veh));
    e->firstDrive = currentDrive;
  }
  if (e->lastDrive != currentDrive || e->drives == 0) e->drives++;
  e->lastDrive = currentDrive;
  e->flags = (e->flags & ~HF_CLEARED) | (pending ? HF_PENDING : HF_STORED);
  if (ff && ff->valid) e->ff = *ff;
}

static void histMarkCleared() {
  for (int i = 0; i < histCount; i++)
    if (vehTag == hist[i].veh) {
      hist[i].flags |= HF_CLEARED;
      hist[i].clearedDrive = currentDrive;
    }
  histSave();
}

static void histEraseVehicle() {
  int n = 0;
  for (int i = 0; i < histCount; i++)
    if (vehTag != hist[i].veh) hist[n++] = hist[i];
  histCount = n;
  histSave();
}

// This vehicle's entries, most recently seen first.
static int histList(int *idx, int max) {
  int n = 0;
  for (int i = 0; i < histCount && n < max; i++)
    if (vehTag == hist[i].veh) idx[n++] = i;
  for (int a = 1; a < n; a++)
    for (int b = a; b > 0 && hist[idx[b]].lastDrive > hist[idx[b - 1]].lastDrive; b--) {
      int t = idx[b]; idx[b] = idx[b - 1]; idx[b - 1] = t;
    }
  return n;
}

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

// Two DTC bytes -> "P0133"
static void dtcFromBytes(uint8_t a, uint8_t b, char code[6]) {
  static const char TYPE[4] = {'P', 'C', 'B', 'U'};
  snprintf(code, 6, "%c%d%X%02X", TYPE[a >> 6], (a >> 4) & 3, a & 0x0F, b);
}

static void addDtc(uint8_t a, uint8_t b, bool pending) {
  if (a == 0 && b == 0) return;  // padding
  char code[6];
  dtcFromBytes(a, b, code);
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

// GM CAN trucks (6L80 etc.): Mode 22 PID 1940 from the transmission module at CAN id 7E2,
// transmission fluid temp = A - 40 deg C. Blocking; only called between normal queries.
static void readGmTransTemp() {
  Pid &p = pids[P_TRANS];
  int8_t s = ELM_GENERAL_ERROR;
  String resp;
  if (elm.sendCommand_Blocking("ATSH7E2") == ELM_SUCCESS) {
    s = elm.sendCommand_Blocking("221940");
    resp = elm.payload;
    elm.sendCommand_Blocking("ATSH7DF");  // back to the normal OBD broadcast address
  }
  int i = resp.indexOf("621940");
  int hi = -1, lo = -1;
  if (i >= 0 && (int)resp.length() >= i + 8) {
    hi = hexVal(resp[i + 6]);
    lo = hexVal(resp[i + 7]);
  }
  int a = (hi >= 0 && lo >= 0) ? (hi << 4 | lo) : -1;
  if (s == ELM_SUCCESS && a >= 0) {
    float f = cToF(a - 40);
    if (!p.valid || fabsf(f - p.value) > 0.05f) p.dirty = true;
    p.value = f;
    p.valid = true;
    p.fails = 0;
    lastEcuOk = millis();
    okCount++;
  } else {
    Serial.printf("Trans temp: state %d reply '%s'\n", s, resp.c_str());
    if (++p.fails >= 3) {
      p.unsupported = true;
      p.retryAt = millis() + 60000;
      if (p.valid) p.dirty = true;
      p.valid = false;
    }
  }
}

// VIN from a Mode 09 PID 02 reply.
//   CAN:   "014" "0:490201314743..." "1:..." "2:..."  (ASCII after 49 02 01)
//   J1850: five lines "49 02 NN d1 d2 d3 d4"           (4 data bytes per line)
static String parseVin(const char *payload) {
  String all(payload), chars, multi;
  int start = 0;
  while (start <= (int)all.length()) {
    int end = all.indexOf('\r', start);
    if (end < 0) end = all.length();
    String line = all.substring(start, end);
    start = end + 1;
    line.trim();
    int colon = line.indexOf(':');
    if (colon >= 0) {
      multi += line.substring(colon + 1);
      continue;
    }
    uint8_t b[32];
    int n = hexToBytes(line, b, sizeof(b));
    if (n >= 4 && b[0] == 0x49 && b[1] == 0x02)
      for (int i = 3; i < n; i++) chars += (char)b[i];
  }
  if (multi.length()) {
    uint8_t b[64];
    int n = hexToBytes(multi, b, sizeof(b));
    if (n >= 4 && b[0] == 0x49 && b[1] == 0x02)
      for (int i = 3; i < n; i++) chars += (char)b[i];
  }
  String v;
  for (unsigned i = 0; i < chars.length(); i++)
    if (isalnum((unsigned char)chars[i])) v += chars[i];
  return v.length() >= 17 ? v.substring(v.length() - 17) : String("");
}

static int yearFromVin(char c) {
  if (c >= '1' && c <= '9') return 2000 + (c - '0');
  const char *L = "ABCDEFGHJKLMNPRSTVWXY";
  const char *p = strchr(L, c);
  return p ? 2010 + (p - L) : 0;
}

// Pick the vehicle profile: from the VIN if the vehicle reports one, else from the protocol.
static void detectVehicle(char protocolChar) {
  vin = "";
  vinYear = 0;
  if (elm.sendCommand_Blocking("0902") == ELM_SUCCESS) vin = parseVin(elm.payload);
  Serial.printf("VIN reply '%s' -> '%s'\n", elm.payload, vin.c_str());
  if (vin.length() == 17) {
    detectedBy = "VIN";
    vinYear = yearFromVin(vin[9]);
    String wmi = vin.substring(0, 3);
    bool gmTruck = (wmi[0] >= '1' && wmi[0] <= '3') && wmi[1] == 'G' && (wmi[2] == 'C' || wmi[2] == 'T');
    if (wmi == "5GT") profile = &PROF_H3;
    else if (gmTruck && isCan) profile = &PROF_SILVERADO;
    else profile = &PROF_GENERIC;
  } else {
    detectedBy = "protocol";
    if (protocolChar == '2') profile = &PROF_H3;             // J1850 VPW
    else if (protocolChar == '6') profile = &PROF_SILVERADO; // CAN 11 bit 500k
    else profile = &PROF_GENERIC;
  }
  Serial.printf("Vehicle: %s (by %s)\n", profile->name, detectedBy.c_str());
}

static void drawCodesPage();

// Freeze frame: the snapshot the engine computer saved when a code set (Mode 02, frame 0).
// Reply "42 <pid> 00 <data...>". Returns false if the vehicle has no frame or no answer.
static bool ffQuery(uint8_t pid, uint8_t *data, int need) {
  char cmd[8];
  snprintf(cmd, sizeof(cmd), "02%02X00", pid);
  if (elm.sendCommand_Blocking(cmd) != ELM_SUCCESS) return false;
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
    if (n >= 3 + need && b[0] == 0x42 && b[1] == pid) {
      memcpy(data, b + 3, need);
      return true;
    }
  }
  return false;
}

// Reads the freeze frame. Sets ffCode to the code that caused it ("" if none).
static bool readFreezeFrame(FreezeFrame &ff, char ffCode[6]) {
  memset(&ff, 0, sizeof(ff));
  ffCode[0] = 0;
  uint8_t d[2];
  if (!ffQuery(0x02, d, 2) || (d[0] == 0 && d[1] == 0)) return false;
  dtcFromBytes(d[0], d[1], ffCode);
  if (ffQuery(0x0C, d, 2)) ff.rpm = ((d[0] << 8) | d[1]) / 4;
  if (ffQuery(0x0D, d, 1)) ff.mph = lroundf(d[0] * 0.621371f);
  if (ffQuery(0x05, d, 1)) ff.coolF = lroundf(cToF(d[0] - 40));
  if (ffQuery(0x0F, d, 1)) ff.iatF = lroundf(cToF(d[0] - 40));
  if (ffQuery(0x04, d, 1)) ff.load = d[0] * 100 / 255;
  if (ffQuery(0x06, d, 1)) ff.stft = (d[0] - 128) * 100 / 128;
  if (ffQuery(0x07, d, 1)) ff.ltft = (d[0] - 128) * 100 / 128;
  ff.valid = 1;
  Serial.printf("Freeze frame for %s: %u rpm, %u mph, %d F\n", ffCode, ff.rpm, ff.mph, ff.coolF);
  return true;
}

// Ask the vehicle for its codes and record them in the saved history.
// show = draw the "Reading" message and the result (CODES page); false when it runs by
// itself after connecting.
static void readCodes(bool show = true) {
  if (show) {
    tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_ACCENT, C_BG);
    tft.drawString("Reading codes...", W / 2, 110, 4);
  }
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

  if (!codesError) {
    bool anyStored = false;
    for (int i = 0; i < dtcCount; i++) anyStored |= !dtcs[i].pending;
    FreezeFrame ff;
    char ffCode[6] = "";
    bool haveFf = anyStored && readFreezeFrame(ff, ffCode);
    for (int i = 0; i < dtcCount; i++)
      histRecord(dtcs[i].code, dtcs[i].pending, (haveFf && strcmp(ffCode, dtcs[i].code) == 0) ? &ff : nullptr);
    if (dtcCount) histSave();
    codeAlert = anyStored ? 2 : (dtcCount ? 1 : 0);
  }
  codesRead = true;
  if (show) {
    codesView = CV_CURRENT;
    drawCodesPage();
  }
}

static void clearCodes() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Clearing codes...", W / 2, 110, 4);
  finishPending();
  bool ok = elm.resetDTC();
  codesView = CV_CURRENT;
  if (ok) {
    histMarkCleared();  // the history keeps them, marked as cleared
    delay(500);
    readCodes();        // show what is left
    codesNote = "Codes cleared. History keeps a record.";
  } else {
    codesRead = true;
    codesError = true;
    codesNote = "Clear failed. Engine must be OFF, key ON.";
  }
  drawCodesPage();
}

static bool codeIsCurrent(const char *code, bool *pending = nullptr) {
  for (int i = 0; i < dtcCount; i++)
    if (strcmp(dtcs[i].code, code) == 0) {
      if (pending) *pending = dtcs[i].pending;
      return true;
    }
  return false;
}

// Word-wrapped text; returns the y below the last line.
static int drawWrapped(const String &text, int x, int y, int maxW, int font, int lineH, int maxLines) {
  String line, word;
  int lines = 0;
  for (unsigned i = 0; i <= text.length() && lines < maxLines; i++) {
    char c = i < text.length() ? text[i] : ' ';
    if (c != ' ') {
      word += c;
      continue;
    }
    if (!word.length()) continue;
    String tryLine = line.length() ? line + " " + word : word;
    if (tft.textWidth(tryLine, font) <= maxW || !line.length()) {
      line = tryLine;
    } else {
      bool last = lines == maxLines - 1;
      drawFit(last ? line + " " + word : line, x, y, font, maxW);
      y += lineH;
      lines++;
      line = word;
      if (last) line = "";
    }
    word = "";
  }
  if (line.length() && lines < maxLines) {
    drawFit(line, x, y, font, maxW);
    y += lineH;
  }
  return y;
}

static void addRow(const char *code, int y) {
  if (rowCount >= MAX_ROWS) return;
  strlcpy(rowCode[rowCount], code, 6);
  rowTop[rowCount] = y;
  rowCount++;
}

// One list row: code, description, optional note on the right.
static void drawCodeRow(const char *code, uint16_t codeColor, String desc, const String &right, int y) {
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(codeColor, C_BG);
  tft.drawString(code, 8, y, 2);
  int rightW = right.length() ? tft.textWidth(right, 2) + 8 : 0;
  tft.setTextColor(C_TEXT, C_BG);
  drawFit(desc, 62, y, 2, W - 70 - rightW);
  if (rightW) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(right, W - 8, y, 2);
  }
  tft.drawFastHLine(8, y + ROW_H - 3, W - 16, C_PANEL);
  addRow(code, y);
}

static void drawCodesCurrent() {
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
    y += 22;
    if (codesNote.length()) {
      tft.setTextColor(codesError ? C_WARN : C_GOOD, C_BG);
      drawFit(codesNote, 8, y, 2, W - 16);
      y += 20;
    }
    if (dtcCount == 0 && !codesError) {
      tft.setTextColor(C_GOOD, C_BG);
      tft.drawString("No trouble codes", W / 2 - tft.textWidth("No trouble codes", 4) / 2, y + 20, 4);
    } else if (dtcCount) {
      tft.setTextColor(C_EDGE, C_BG);
      tft.drawString("Tap a code for details", 8, y, 1);
      y += 12;
    }
    int maxRows = min(MAX_ROWS, (B3[0].y - 2 - y) / ROW_H);
    for (int i = 0; i < dtcCount && i < maxRows; i++) {
      if (i == maxRows - 1 && dtcCount > maxRows) {
        tft.setTextColor(C_LABEL, C_BG);
        tft.drawString(String("+") + (dtcCount - i) + " more: see HISTORY", 8, y, 2);
        break;
      }
      HistEntry *e = histFind(dtcs[i].code);
      String right = (e && e->ff.valid) ? "FF" : "";
      drawCodeRow(dtcs[i].code, dtcs[i].pending ? C_WARN : C_BAD,
                  (dtcs[i].pending ? "(pending) " : "") + dtcDescription(dtcs[i].code), right, y);
      y += ROW_H;
    }
  }
  drawButton(B3[0], "READ", C_ACCENT);
  drawButton(B3[1], "HISTORY", C_TEXT);
  drawButton(B3[2], "CLEAR", C_WARN);
}

static const int HIST_ROWS = 7;

static void drawCodesHistory() {
  int idx[HIST_MAX];
  int n = histList(idx, HIST_MAX);
  int pages = max(1, (n + HIST_ROWS - 1) / HIST_ROWS);
  if (histPage >= pages) histPage = 0;

  int y = TAB_H + 6;
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  String title = String("History: ") + (vinYear ? String(vinYear) + " " : String("")) + profile->name;
  drawFit(title, 8, y, 2, 200);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(String("drive ") + currentDrive + (pages > 1 ? String("  ") + (histPage + 1) + "/" + pages : String("")), W - 8, y, 2);
  y += 22;
  tft.setTextDatum(TL_DATUM);
  if (n == 0) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("No codes recorded yet.", 8, y + 20, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Codes are saved each time they are read", 8, y + 46, 2);
    tft.drawString("(automatically after connecting).", 8, y + 64, 2);
  }
  for (int r = 0; r < HIST_ROWS && histPage * HIST_ROWS + r < n; r++) {
    const HistEntry &e = hist[idx[histPage * HIST_ROWS + r]];
    bool pend;
    bool now = codeIsCurrent(e.code, &pend);
    uint16_t c = now ? (pend ? C_WARN : C_BAD) : C_LABEL;
    String right = String("x") + e.drives + (e.lastDrive == currentDrive ? "" : String(" #") + e.lastDrive);
    drawCodeRow(e.code, c, dtcDescription(e.code), right, y);
    y += ROW_H;
  }
  drawButton(B3[0], "BACK", C_TEXT);
  drawButton(B3[1], pages > 1 ? "NEXT PAGE" : "PAGE", pages > 1 ? C_ACCENT : C_EDGE);
  drawButton(B3[2], "ERASE", n ? C_WARN : C_EDGE);
}

static void drawCodeDetail() {
  const char *code = detailCode;
  bool pend = false;
  bool now = codeIsCurrent(code, &pend);
  HistEntry *e = histFind(code);

  int y = TAB_H + 4;
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(now ? (pend ? C_WARN : C_BAD) : C_LABEL, C_BG);
  tft.drawString(code, 8, y, 4);
  tft.setTextDatum(TR_DATUM);
  String status = now ? (pend ? "PENDING now" : "STORED now") : (e && (e->flags & HF_CLEARED) ? "Cleared" : "Not present now");
  tft.drawString(status, W - 8, y + 5, 2);
  y += 28;

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_TEXT, C_BG);
  y = drawWrapped(dtcFullDescription(code), 8, y, W - 16, 2, 16, 3) + 4;

  tft.setTextColor(C_LABEL, C_BG);
  if (e) {
    String l1 = String("First seen drive ") + e->firstDrive + ", last drive " + e->lastDrive + " (now " + currentDrive + ")";
    drawFit(l1, 8, y, 2, W - 16);
    y += 17;
    String l2 = String("Seen on ") + e->drives + (e->drives == 1 ? " drive" : " drives");
    if (e->clearedDrive) l2 += String(", cleared on drive ") + e->clearedDrive;
    drawFit(l2, 8, y, 2, W - 16);
    y += 19;
  }

  if (e && e->ff.valid) {
    const FreezeFrame &f = e->ff;
    tft.setTextColor(C_ACCENT, C_BG);
    tft.drawString("Freeze frame (when the code set):", 8, y, 2);
    y += 17;
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(String(f.rpm) + " rpm", 8, y, 2);
    tft.drawString(String(f.mph) + " mph", 112, y, 2);
    tft.drawString(String("Coolant ") + f.coolF + " F", 200, y, 2);
    y += 17;
    tft.drawString(String("Load ") + f.load + "%", 8, y, 2);
    tft.drawString(String("Trim ") + (f.stft > 0 ? "+" : "") + f.stft + "/" + (f.ltft > 0 ? "+" : "") + f.ltft, 112, y, 2);
    tft.drawString(String("Intake ") + f.iatF + " F", 200, y, 2);
  } else if (y < 180) {
    tft.setTextColor(C_EDGE, C_BG);
    tft.drawString("No freeze frame for this code.", 8, y, 2);
  }
  drawButton(B3[0], "BACK", C_TEXT);
}

static void drawConfirm(const char *title, const char *l1, const char *l2, const char *l3, const char *warn, const char *okLabel) {
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_WARN, C_BG);
  tft.drawString(title, W / 2, 40, 4);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString(l1, W / 2, 82, 2);
  tft.drawString(l2, W / 2, 100, 2);
  tft.drawString(l3, W / 2, 118, 2);
  tft.setTextColor(C_WARN, C_BG);
  tft.drawString(warn, W / 2, 150, 2);
  drawButton(BTN_CANCEL, "CANCEL", C_LABEL);
  drawButton(BTN_CONFIRM, okLabel, C_BAD);
}

static void drawCodesPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  rowCount = 0;
  switch (codesView) {
    case CV_CURRENT: drawCodesCurrent(); break;
    case CV_HISTORY: drawCodesHistory(); break;
    case CV_DETAIL: drawCodeDetail(); break;
    case CV_CONFIRM_CLEAR:
      drawConfirm("Clear all trouble codes?", "Turns off the check engine light and",
                  "resets the emissions readiness monitors", "(the truck re-learns them while driving).",
                  "Engine OFF, key ON.", "CLEAR CODES");
      break;
    case CV_CONFIRM_ERASE:
      drawConfirm("Erase code history?", "Deletes the saved history for this", "vehicle on the CYD. Nothing is sent",
                  "to the truck.", "This cannot be undone.", "ERASE");
      break;
  }
}

static void codesTap(int x, int y) {
  switch (codesView) {
    case CV_CURRENT:
      if (hit(B3[0], x, y)) readCodes();
      else if (hit(B3[1], x, y)) {
        codesView = CV_HISTORY;
        histPage = 0;
        drawCodesPage();
      } else if (hit(B3[2], x, y)) {
        codesView = CV_CONFIRM_CLEAR;
        drawCodesPage();
      }
      break;
    case CV_HISTORY: {
      int idx[HIST_MAX];
      int n = histList(idx, HIST_MAX);
      if (hit(B3[0], x, y)) {
        codesView = CV_CURRENT;
        drawCodesPage();
      } else if (hit(B3[1], x, y) && n > HIST_ROWS) {
        histPage++;
        drawCodesPage();
      } else if (hit(B3[2], x, y) && n) {
        codesView = CV_CONFIRM_ERASE;
        drawCodesPage();
      }
      break;
    }
    case CV_DETAIL:
      if (hit(B3[0], x, y)) {
        codesView = detailBack;
        drawCodesPage();
      }
      return;
    case CV_CONFIRM_CLEAR:
      if (hit(BTN_CONFIRM, x, y)) clearCodes();
      else if (hit(BTN_CANCEL, x, y)) {
        codesView = CV_CURRENT;
        drawCodesPage();
      }
      return;
    case CV_CONFIRM_ERASE:
      if (hit(BTN_CONFIRM, x, y)) {
        histEraseVehicle();
        codesView = CV_HISTORY;
        drawCodesPage();
      } else if (hit(BTN_CANCEL, x, y)) {
        codesView = CV_HISTORY;
        drawCodesPage();
      }
      return;
  }
  // a tap on a code row opens its details
  if (codesView == CV_CURRENT || codesView == CV_HISTORY) {
    for (int i = 0; i < rowCount; i++)
      if (y >= rowTop[i] - 2 && y < rowTop[i] + ROW_H - 2 && y < B3[0].y) {
        detailBack = codesView;
        strlcpy(detailCode, rowCode[i], sizeof(detailCode));
        codesView = CV_DETAIL;
        drawCodesPage();
        return;
      }
  }
}

// ------------------------------------------------------------------ link page
static const Btn BTN_RECONNECT = {4, 200, 100, 36};
static const Btn BTN_NEWADAPTER = {110, 200, 100, 36};
static const Btn BTN_TOUCHCAL = {216, 200, 100, 36};

static void drawLinkRow(int row, const char *label, const String &value, uint16_t color = C_TEXT) {
  int y = TAB_H + 4 + row * 20;
  tft.fillRect(0, y, W, 18, C_BG);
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
  drawLinkRow(5, "Status", st, c);
  drawLinkRow(6, "Readings/sec", String(readingsPerSec, 1));
  const Pid &v = pids[P_VOLT];
  drawLinkRow(7, "Battery", v.valid ? String(v.value, 1) + " V" : String("--"));
}

static void drawLinkPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  String veh = (vinYear ? String(vinYear) + " " : String("")) + profile->name + " (by " + detectedBy + ")";
  drawLinkRow(0, "Vehicle", veh);
  drawLinkRow(1, "VIN", vin.length() ? vin : String("not reported"));
  drawLinkRow(2, "Adapter", (adapterName.length() ? adapterName : String("(no name)")) + "  " + macToString(adapterMac));
  drawLinkRow(3, "ELM version", elmVersion);
  drawLinkRow(4, "Protocol", protoText);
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
  else if (page == PG_MORE) drawMoreStatic();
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
  showMessage("Talking to the truck", "Reading the VIN...", protoText);
  detectVehicle(pc);
  histStartDrive();
  // Check for codes once per connection, so the history builds up without tapping READ.
  showMessage("Talking to the truck", "Checking for trouble codes...", profile->name);
  readCodes(false);
  resetPids();
  nextTransAt = 0;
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

  for (int i = 0; i < N_TABS; i++) {
    if (hit(TABS[i], x, y)) {
      if ((int)page != i) {
        page = (Page)i;
        codesView = CV_CURRENT;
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
    codesTap(x, y);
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
#ifdef ENV_CYD2B
  // Gamma curve selection for the cyd2b panel (same as CYD-PhotoFrame)
  tft.writecommand(0x26);
  tft.writedata(2);
  delay(120);
  tft.writecommand(0x26);
  tft.writedata(1);
#endif
  // Bigger panels (3.5"): draw the 320x240 layout centred. All drawing and the touch
  // calibration use viewport coordinates, so nothing else needs to know.
  if (tft.width() > W || tft.height() > H) tft.setViewport((tft.width() - W) / 2, (tft.height() - H) / 2, W, H);
  ledcSetup(BL_CHANNEL, 5000, 8);
  ledcAttachPin(BL_PIN, BL_CHANNEL);

  prefs.begin("cydobd", false);
  dimmed = prefs.getBool("dim", false);
  setBacklight();
  histLoad();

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
      else if (page == PG_MORE) updateMore();
      break;
    }
  }
  delay(1);
}
