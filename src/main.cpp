// CYD ThermoMaven display -- Home Assistant mode.
//
// Shows the current probe temperature, target temperature and cooking state for a
// ThermoMaven G1 probe, read from Home Assistant's REST API. Tap the target
// temperature to bring up a number pad and change it (calls climate.set_temperature).
//
// The touch driver, 5-point calibration and WiFi bring-up are ported from this user's
// CYD-OBD2 / CYD-PhotoFrame firmware, which already run on this exact board. Touch
// calibration is imported from CYD-OBD2's saved NVS data on first boot so moving to
// this firmware over /update does not require recalibrating.
//
// A second, standalone mode that talks to the ThermoMaven cloud API directly (no Home
// Assistant needed) is planned as a later addition, selectable from the settings page.

#include <Arduino.h>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <WiFi.h>
#include <WebServer.h>
#include <ElegantOTA.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <MD5Builder.h>
#include <time.h>
#include <esp_system.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <TFT_eSPI.h>
#include <lvgl.h>
#include <TouchWifiProvisioner.h>
#include "favicon.h"
#include <esp_heap_caps.h>
#include <multi_heap.h>
#include <mbedtls/platform.h>
#include <mbedtls/base64.h>
#include <vector>
#include <esp_rom_sys.h>

#define FW_VERSION "0.9.23"
// Each board gets its own hostname so several can run on the network at once instead of
// colliding over the same thermomaven.local name.
#ifdef BOARD_FREENOVE4
#define HOSTNAME "thermomaven4"
#elif defined(BOARD_FREENOVE28)
#define HOSTNAME "thermomaven28"
#else
#define HOSTNAME "thermomaven"
#endif
// cyd40 and freenove4's panels are physically 480x320 (3:2); the original board (and
// this UI's original design) is 320x240 (4:3). Rather than letterbox the smaller layout
// inside the bigger panel, those builds use the full native size and the layout below
// scales its absolute pixel positions by H/240 (and targetBox by W/320 too) so it fills
// the screen.
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
static const int W = 480, H = 320;
#else
static const int W = 320, H = 240;
#endif

// Screen colours follow cfg.lightTheme (switched from the web page). The light theme
// uses darker green/yellow/orange, since the bright ones are unreadable on white.
#define C_BG (cfg.lightTheme ? 0xFFFF : 0x0000)
#define C_PANEL (cfg.lightTheme ? 0xE71C : 0x2104)
#define C_TEXT (cfg.lightTheme ? 0x0000 : 0xFFFF)
#define C_LABEL (cfg.lightTheme ? 0x6B4D : 0x8410)
#define C_ACCENT (cfg.lightTheme ? 0xE320 : 0xFD20)  // orange
#define C_GOOD (cfg.lightTheme ? 0x0460 : 0x07E0)    // green
#define C_WARN (cfg.lightTheme ? 0xB400 : 0xFFE0)    // yellow
#define C_BAD (cfg.lightTheme ? 0xC800 : 0xF800)     // red
#define C_AMBER (cfg.lightTheme ? 0xCC00 : 0xFDE0)   // probe nearing target

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

// ------------------------------------------------------------------ settings (NVS)
struct Settings {
  bool flipped = false;        // screen turned 180 degrees
  // true fixes a color quirk specific to the 2.8" board's ILI9341_2_DRIVER; cyd40's
  // ST7796 panel doesn't have that quirk and looks inverted with it on. freenove4 (also
  // ST7796, but driven with the TFT_INVERSION_ON build flag already set for its wiring)
  // needs it on too, confirmed on real hardware -- without it the screen was unreadable.
#ifdef BOARD_CYD40
  bool invertColors = false;
#else
  bool invertColors = true;
#endif
  bool lightTheme = false;     // screen (and web page) light instead of dark
  int warnDeg = 25;            // probe shows amber within this many degrees below target
  // For the graph's clock labels only -- the board has no other use for local time (the
  // ThermoMaven API request signing that needs real time uses UTC straight from NTP).
  // Index into TZ_OPTIONS below; a named zone (not a fixed minute offset) so DST applies
  // itself on the right date instead of needing a manual flip twice a year.
  int tzIndex = 4;              // default: UTC
  String haUrl = "http://homeassistant.local:8123";
  String haToken = "";
  String climateEntity = "climate.kitchen_thermomaven_g1_rmna_probe_1_control";
  String cookStateEntity = "sensor.kitchen_thermomaven_g1_rmna_cooking_state";
  String grillEntity = "sensor.kitchen_thermomaven_g1_rmna_probe_1_ambient_temperature";
  String remainingEntity = "sensor.kitchen_thermomaven_g1_rmna_remaining_cook_time";

  // Standalone mode: talk to the ThermoMaven cloud account directly, no Home Assistant
  // needed ("standalone", the default), or "ha" to go through Home Assistant instead.
  String tmMode = "standalone";
  String tmEmail = "";
  String tmPassword = "";
  String tmRegion = "US";

  // MQTT (AWS IoT) client identity for live probe data. ThermoMaven hands these out as
  // a PKCS#12 bundle encrypted with a legacy scheme (RC2-40 + indefinite-length BER)
  // the ESP32's crypto library can't parse, so they're extracted to plain PEM once
  // (see README) and pasted in here instead of being re-derived on every boot.
  String tmClientCert = "";
  String tmClientKey = "";
};
Settings cfg;

static void settingsLoad() {
  prefs.begin("thermomaven", true);
  cfg.flipped = prefs.getBool("flip", cfg.flipped);
  cfg.invertColors = prefs.getBool("inv", cfg.invertColors);
  cfg.lightTheme = prefs.getBool("light", cfg.lightTheme);
  cfg.warnDeg = prefs.getInt("warnDeg", cfg.warnDeg);
  cfg.tzIndex = prefs.getInt("tzIdx", cfg.tzIndex);
  cfg.haUrl = prefs.getString("haUrl", cfg.haUrl);
  cfg.haToken = prefs.getString("haTok", cfg.haToken);
  cfg.climateEntity = prefs.getString("climEnt", cfg.climateEntity);
  cfg.cookStateEntity = prefs.getString("cookEnt", cfg.cookStateEntity);
  cfg.grillEntity = prefs.getString("grillEnt", cfg.grillEntity);
  cfg.remainingEntity = prefs.getString("remEnt", cfg.remainingEntity);
  cfg.tmMode = prefs.getString("tmMode", cfg.tmMode);
  cfg.tmEmail = prefs.getString("tmEmail", cfg.tmEmail);
  cfg.tmPassword = prefs.getString("tmPass", cfg.tmPassword);
  cfg.tmRegion = prefs.getString("tmRegion", cfg.tmRegion);
  cfg.tmClientCert = prefs.getString("tmCert", cfg.tmClientCert);
  cfg.tmClientKey = prefs.getString("tmKey", cfg.tmClientKey);
  prefs.end();
}

static void settingsSave() {
  prefs.begin("thermomaven", false);
  prefs.putBool("flip", cfg.flipped);
  prefs.putBool("inv", cfg.invertColors);
  prefs.putBool("light", cfg.lightTheme);
  prefs.putInt("warnDeg", cfg.warnDeg);
  prefs.putInt("tzIdx", cfg.tzIndex);
  prefs.putString("haUrl", cfg.haUrl);
  prefs.putString("haTok", cfg.haToken);
  prefs.putString("climEnt", cfg.climateEntity);
  prefs.putString("cookEnt", cfg.cookStateEntity);
  prefs.putString("grillEnt", cfg.grillEntity);
  prefs.putString("remEnt", cfg.remainingEntity);
  prefs.putString("tmMode", cfg.tmMode);
  prefs.putString("tmEmail", cfg.tmEmail);
  prefs.putString("tmPass", cfg.tmPassword);
  prefs.putString("tmRegion", cfg.tmRegion);
  prefs.putString("tmCert", cfg.tmClientCert);
  prefs.putString("tmKey", cfg.tmClientKey);
  prefs.end();
}

static void applyRotation() { tft.setRotation(cfg.flipped ? 3 : 1); }
static void applyInversion() { tft.invertDisplay(cfg.invertColors); }

// ------------------------------------------------------------------ touch
// Same 5-point affine calibration either way (below); only the raw ADC read differs,
// since the two boards wire the XPT2046 touch controller differently.
struct RawTouch {
  uint16_t xRaw, yRaw, zRaw;
};
static float touchAff[6];
static bool haveAff = false;
#ifdef BOARD_CYD40
// TFT_eSPI's own calibration data format (used instead of touchAff/fitAffine below --
// see calibrateTouch()/touchXY() for why), matching CYD-PhotoFrame's cyd35 touch path.
static uint16_t touchCalData[5];
#endif

#if !defined(BOARD_CYD40) && !defined(BOARD_FREENOVE4) && !defined(BOARD_FREENOVE28)
// bit-banged XPT2046 on its own dedicated pins (not shared with the TFT's SPI bus),
// same driver as CYD-OBD2 / CYD-PhotoFrame's 2.8" build.
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33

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

#elif defined(BOARD_CYD40)
// This board's XPT2046 shares the TFT's own SPI bus (a separate chip-select, not its own
// dedicated pins) -- TFT_eSPI has built-in support for that wiring (enabled by the
// TOUCH_CS build flag), so this uses its raw-read functions instead of bit-banging our
// own. getTouchRaw() always returns true; getTouchRawZ() is the pressure check.
static void xptBegin() {}  // TFT_eSPI's tft.init() already brings the shared SPI bus up

static bool rawTouched(RawTouch &p) {
  uint16_t z = tft.getTouchRawZ();
  if (z < 400) return false;  // same threshold the dedicated-pin driver uses
  uint16_t x, y;
  tft.getTouchRaw(&x, &y);
  p.xRaw = x;
  p.yRaw = y;
  p.zRaw = z;
  return true;
}
#else
// BOARD_FREENOVE4 / BOARD_FREENOVE28: FT6336U capacitive touch over I2C -- a different
// mechanism entirely from the two boards above (no shared SPI bus, no pressure reading),
// but identical wiring (same I2C pins/address) on both these boards. Ported from
// CYD-PhotoFrame's touch.cpp: the controller reports the panel's native portrait frame
// (rawX 0..W_landscape-1, rawY 0..H_landscape-1 -- a 90-degree-rotated panel's portrait
// width/height swap with its landscape height/width), remapped below into whichever of
// this firmware's two landscape rotations (tft.setRotation(1) or (3), see
// applyRotation()) is active. zRaw has no real meaning for capacitive touch; it's just
// set above rawTouched()'s 400 threshold so a touch reads as "pressed" like the other
// boards' resistive drivers.
#include <Wire.h>
#include "FT6336U.h"
#define FT_I2C_SDA 16
#define FT_I2C_SCL 15
#define FT_TOUCH_RST 18
#define FT_TOUCH_INT 17
#define FT_ADDR 0x38
#define FT_REG_TD_STATUS 0x02  // then P1_XH, P1_XL, P1_YH, P1_YL

static FT6336U ctp(FT_I2C_SDA, FT_I2C_SCL, FT_TOUCH_RST, FT_TOUCH_INT);

static void xptBegin() {
  ctp.begin();  // only used for its reset/init sequence -- reads below bypass its slow scan()
  Wire.setClock(400000);
}

static bool rawTouched(RawTouch &p) {
  Wire.beginTransmission(FT_ADDR);
  Wire.write(FT_REG_TD_STATUS);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)FT_ADDR, (uint8_t)5) != 5) return false;
  uint8_t status = Wire.read() & 0x0F;
  uint8_t xh = Wire.read(), xl = Wire.read(), yh = Wire.read(), yl = Wire.read();
  if (status == 0 || status > 2) return false;
  int rawX = ((xh & 0x0F) << 8) | xl;
  int rawY = ((yh & 0x0F) << 8) | yl;
  int x, y;
  switch (tft.getRotation() & 3) {
    case 3: x = (W - 1) - rawY; y = rawX; break;            // USB on the left
    case 1: x = rawY; y = (H - 1) - rawX; break;             // USB on the right (flipped)
    default: x = rawX; y = rawY; break;                      // portrait, unused by this firmware
  }
  p.xRaw = (uint16_t)constrain(x, 0, W - 1);
  p.yRaw = (uint16_t)constrain(y, 0, H - 1);
  p.zRaw = 4095;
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

static void showMessage(const char *title, const String &l1 = "", const String &l2 = "", uint16_t color = C_ACCENT) {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_BG);
  tft.drawString(title, W / 2, H / 2 - 28, 4);
  tft.setTextColor(C_TEXT, C_BG);
  if (l1.length()) tft.drawString(l1, W / 2, H / 2 + 4, 2);
  if (l2.length()) tft.drawString(l2, W / 2, H / 2 + 24, 2);
}

static void calibrateTouch() {
#ifdef BOARD_CYD40
  // Use TFT_eSPI's own built-in calibration instead of this function's custom 5-point
  // affine fit below -- it draws its own corner arrow targets (not crosshairs) and
  // handles the raw-ADC-to-pixel mapping internally via setTouch(), exactly matching
  // CYD-PhotoFrame's working cyd35 touch path. Must run after applyRotation(), since
  // the calibration it produces is tied to whatever rotation is active when it runs.
  showMessage("Touch calibration", "Touch each corner target as it appears");
  delay(1200);
  tft.calibrateTouch(touchCalData, TFT_MAGENTA, TFT_BLACK, 15);
  prefs.begin("thermomaven", false);
  prefs.putBytes("touchCal", touchCalData, sizeof(touchCalData));
  prefs.end();
  haveAff = true;
  return;
#endif
#if defined(BOARD_FREENOVE4) || defined(BOARD_FREENOVE28)
  // Capacitive touch reports absolute panel coordinates directly (see rawTouched()
  // above) -- no calibration step needed.
  haveAff = true;
  return;
#endif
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
      tft.drawFastHLine(tx[i] - 14, ty[i], 29, C_TEXT);
      tft.drawFastVLine(tx[i], ty[i] - 14, 29, C_TEXT);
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
      sx[i] = cfg.flipped ? W - 1 - tx[i] : tx[i];
      sy[i] = cfg.flipped ? H - 1 - ty[i] : ty[i];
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
    prefs.begin("thermomaven", false);
    prefs.putBytes("aff", touchAff, sizeof(touchAff));
    prefs.end();
  }
}

static bool touchXY(int &x, int &y) {
#ifdef BOARD_CYD40
  // tft.getTouch() applies the calibration from tft.setTouch()/calibrateTouch() above,
  // already in the current rotation's pixel space (0..W-1, 0..H-1) -- no separate
  // flip/affine math needed, matching CYD-PhotoFrame's touchReadXY() for this wiring.
  uint16_t ux, uy;
  if (!tft.getTouch(&ux, &uy, 300)) return false;
  x = constrain((int)ux, 0, W - 1);
  y = constrain((int)uy, 0, H - 1);
  return true;
#endif
#if defined(BOARD_FREENOVE4) || defined(BOARD_FREENOVE28)
  // rawTouched() above already maps into pixel space for whichever rotation is active
  // (it reads tft.getRotation() itself) -- no separate flip/affine math needed here,
  // same reasoning as the BOARD_CYD40 branch above.
  RawTouch fp;
  if (!rawTouched(fp)) return false;
  x = fp.xRaw;
  y = fp.yRaw;
  return true;
#endif
  RawTouch p;
  if (!rawTouched(p)) return false;
  if (haveAff) {
    x = lroundf(touchAff[0] * p.xRaw + touchAff[1] * p.yRaw + touchAff[2]);
    y = lroundf(touchAff[3] * p.xRaw + touchAff[4] * p.yRaw + touchAff[5]);
  } else {
    x = map(p.xRaw, 0, 4095, 0, W - 1);
    y = map(p.yRaw, 0, 4095, 0, H - 1);
  }
  if (cfg.flipped) {
    x = W - 1 - x;
    y = H - 1 - y;
  }
  x = constrain(x, 0, W - 1);
  y = constrain(y, 0, H - 1);
  return true;
}

// Loads the affine calibration saved under our own namespace, or -- the first time
// this firmware runs on a board that was running CYD-OBD2 -- imports its calibration
// so the board does not need to be recalibrated just because the firmware changed.
static void loadTouchAff() {
#ifdef BOARD_CYD40
  // Separate NVS key/format from the "aff" blob below -- this board uses TFT_eSPI's own
  // calibration data (5 uint16_t), not this file's custom 6-float affine fit, and the
  // CYD-OBD2 import below doesn't apply to it either (that project doesn't run on cyd40).
  prefs.begin("thermomaven", true);
  haveAff = prefs.getBytes("touchCal", touchCalData, sizeof(touchCalData)) == sizeof(touchCalData);
  prefs.end();
  if (haveAff) tft.setTouch(touchCalData);
  return;
#endif
#if defined(BOARD_FREENOVE4) || defined(BOARD_FREENOVE28)
  // No calibration data to load -- see calibrateTouch().
  haveAff = true;
  return;
#endif
  prefs.begin("thermomaven", true);
  haveAff = prefs.getBytes("aff", touchAff, sizeof(touchAff)) == sizeof(touchAff);
  prefs.end();
  if (!haveAff) {
    Preferences legacy;
    legacy.begin("cydobd", true);
    haveAff = legacy.getBytes("aff", touchAff, sizeof(touchAff)) == sizeof(touchAff);
    legacy.end();
    if (haveAff) {
      prefs.begin("thermomaven", false);
      prefs.putBytes("aff", touchAff, sizeof(touchAff));
      prefs.end();
      Serial.println("Touch calibration imported from CYD-OBD2's saved data");
    }
  }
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
  if (tap) { x = tx; y = ty; }
  return tap;
}

// ------------------------------------------------------------------ buttons
struct Btn { int x, y, w, h; };

static bool hit(const Btn &b, int x, int y) {
  return x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h;
}

static void drawButtonEx(const Btn &b, const char *label, uint16_t borderColor, uint16_t fillColor, uint16_t textColor, uint8_t font = 4) {
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 6, fillColor);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 6, borderColor);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(textColor, fillColor);
  tft.drawString(label, b.x + b.w / 2, b.y + b.h / 2, font);
}

static void drawButton(const Btn &b, const char *label, uint16_t color) {
  drawButtonEx(b, label, color, C_PANEL, color);
}

// ------------------------------------------------------------------ Home Assistant
struct CookStatus {
  bool haOk = false;
  float current = NAN;
  float target = NAN;
  float grill = NAN;
  float remainingSec = NAN;
  float probeBattery = NAN;  // %, standalone mode only (NAN = not reported, e.g. probe docked)
  float baseBattery = NAN;   // %, standalone mode only
  String baseBatteryStatus;  // "normal" / "low" / "charging" (standalone mode only)
  String cookState = "unknown";
  uint32_t lastOkMs = 0;
};
CookStatus cook;

// Guards cfg (read by the poll task, written by the web settings handler) and cook
// (written by the poll task, read by the display). HA polling happens on its own
// FreeRTOS task on the other core so a slow/blocked HTTP request never freezes touch
// handling on the main loop -- a tap landing mid-request used to just be dropped.
static SemaphoreHandle_t stateMutex;

// Rolling history of probe/grill/target temps, sampled once a minute, for the graph
// opened by tapping either temperature (device screen and web page both read this same
// buffer). 480 points = 8 hours, comfortably past the longest low-and-slow cooks
// (brisket, pork shoulder) this is likely to see. RAM only -- a reboot loses it, same
// as everything else in `cook`.
struct HistSample { uint32_t sec; int16_t probe, grill, target; };  // sec = real UTC epoch seconds
static const int HIST_CAP = 480;
static HistSample hist[HIST_CAP];
static int histHead = 0, histCount = 0;  // histHead = next write slot (circular)

// Temperatures are stored in tenths of a degree, same as the wire format; INT16_MIN
// (never a real reading) marks a gap, e.g. the probe docked or not set up yet.
static int16_t histEnc(float v) { return isnan(v) ? INT16_MIN : (int16_t)lroundf(v * 10); }
static float histDec(int16_t v) { return v == INT16_MIN ? NAN : v / 10.0f; }

// Needs real epoch time for the graph's clock labels -- stamping samples with millis()
// uptime instead (as this did at first) can't be converted to a time of day at all. NTP
// sync (configTime(), called once WiFi comes up) usually lands within a few seconds, so
// skipping samples until then costs at most the first point or two, never the whole
// buffer. Same "is it synced yet" check and threshold as tmEpochMs() above.
static void histSample() {
  time_t now = time(nullptr);
  if (now < 1700000000) return;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);
  hist[histHead] = {(uint32_t)now, histEnc(snap.current), histEnc(snap.grill), histEnc(snap.target)};
  histHead = (histHead + 1) % HIST_CAP;
  if (histCount < HIST_CAP) histCount++;
}

// Oldest held sample at index 0, newest at histCount-1.
static const HistSample &histAt(int i) {
  int start = (histHead - histCount + HIST_CAP) % HIST_CAP;
  return hist[(start + i) % HIST_CAP];
}

// Named zones, not fixed minute offsets -- a fixed offset needs a manual flip twice a year
// and silently drifts an hour off from any clock (like the browser's) that applies DST on
// its own, which is exactly the mismatch reported between the device graph and a screen
// grab. POSIX TZ rule strings (set via setenv()+tzset(), applied in applyTimezone()) make
// localtime_r() do the DST math itself, on the correct date, for the life of the firmware.
struct TzOption { const char *label; const char *posix; };
static const TzOption TZ_OPTIONS[] = {
  {"US Eastern",     "EST5EDT,M3.2.0,M11.1.0"},
  {"US Central",     "CST6CDT,M3.2.0,M11.1.0"},
  {"US Mountain",    "MST7MDT,M3.2.0,M11.1.0"},
  {"US Pacific",     "PST8PDT,M3.2.0,M11.1.0"},
  {"UTC",            "UTC0"},
  {"UK / Ireland",   "GMT0BST,M3.5.0/1,M10.5.0"},
  {"Central Europe", "CET-1CEST,M3.5.0,M10.5.0/3"},
  {"India",          "IST-5:30"},
  {"Japan",          "JST-9"},
};
static const int TZ_OPTION_COUNT = sizeof(TZ_OPTIONS) / sizeof(TZ_OPTIONS[0]);

static void applyTimezone() {
  int i = constrain(cfg.tzIndex, 0, TZ_OPTION_COUNT - 1);
  setenv("TZ", TZ_OPTIONS[i].posix, 1);
  tzset();
}

// For the device's own graph axis -- the web page's graph instead sends the browser raw
// epoch seconds and lets it localize with the viewer's own timezone, which needs none of
// this.
static String clockLabel(uint32_t epochSec) {
  time_t t = (time_t)epochSec;
  struct tm tmv;
  localtime_r(&t, &tmv);
  int h = tmv.tm_hour % 12;
  if (h == 0) h = 12;
  char buf[8];
  snprintf(buf, sizeof(buf), "%d:%02d%c", h, tmv.tm_min, tmv.tm_hour < 12 ? 'a' : 'p');
  return String(buf);
}

// Separate from stateMutex: guards tmMqtt/tmTlsClient themselves (not just the fields
// above), since tmSetTarget() publishes from the UI/web thread while tmPoll() drives
// the same PubSubClient's connect()/loop() from the poll task -- neither is safe to
// call concurrently from two cores on the same socket. Kept separate from stateMutex
// so a slower MQTT op (connect() in particular) can't stall quick cfg/cook snapshots.
static SemaphoreHandle_t tmMqttMutex;

static bool haFetchClimate() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  if (cfg.haToken.length() == 0) { xSemaphoreGive(stateMutex); return false; }
  HTTPClient http;
  String url = cfg.haUrl + "/api/states/" + cfg.climateEntity;
  String token = cfg.haToken;
  xSemaphoreGive(stateMutex);
  if (!http.begin(url)) return false;
  http.addHeader("Authorization", "Bearer " + token);
  http.setTimeout(4000);
  int code = http.GET();
  bool ok = false;
  if (code == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      float current = doc["attributes"]["current_temperature"] | NAN;
      float target = doc["attributes"]["temperature"] | NAN;
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      cook.current = current;
      cook.target = target;
      xSemaphoreGive(stateMutex);
      ok = true;
    }
  } else {
    Serial.printf("HA climate GET -> %d\n", code);
  }
  http.end();
  return ok;
}

static bool haFetchCookState() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool skip = cfg.haToken.length() == 0 || cfg.cookStateEntity.length() == 0;
  String url = cfg.haUrl + "/api/states/" + cfg.cookStateEntity;
  String token = cfg.haToken;
  xSemaphoreGive(stateMutex);
  if (skip) return false;
  HTTPClient http;
  if (!http.begin(url)) return false;
  http.addHeader("Authorization", "Bearer " + token);
  http.setTimeout(4000);
  int code = http.GET();
  bool ok = false;
  if (code == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      String state = String((const char *)(doc["state"] | "unknown"));
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      cook.cookState = state;
      xSemaphoreGive(stateMutex);
      ok = true;
    }
  }
  http.end();
  return ok;
}

static bool haFetchGrillTemp() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool skip = cfg.haToken.length() == 0 || cfg.grillEntity.length() == 0;
  String url = cfg.haUrl + "/api/states/" + cfg.grillEntity;
  String token = cfg.haToken;
  xSemaphoreGive(stateMutex);
  if (skip) return false;
  HTTPClient http;
  if (!http.begin(url)) return false;
  http.addHeader("Authorization", "Bearer " + token);
  http.setTimeout(4000);
  int code = http.GET();
  bool ok = false;
  if (code == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      String s = String((const char *)(doc["state"] | ""));
      float grill = (s.length() == 0 || s == "unknown" || s == "unavailable") ? NAN : s.toFloat();
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      cook.grill = grill;
      xSemaphoreGive(stateMutex);
      ok = true;
    }
  }
  http.end();
  return ok;
}

static bool haFetchRemaining() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool skip = cfg.haToken.length() == 0 || cfg.remainingEntity.length() == 0;
  String url = cfg.haUrl + "/api/states/" + cfg.remainingEntity;
  String token = cfg.haToken;
  xSemaphoreGive(stateMutex);
  if (skip) return false;
  HTTPClient http;
  if (!http.begin(url)) return false;
  http.addHeader("Authorization", "Bearer " + token);
  http.setTimeout(4000);
  int code = http.GET();
  bool ok = false;
  if (code == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      String s = String((const char *)(doc["state"] | ""));
      float remaining = (s.length() == 0 || s == "unknown" || s == "unavailable") ? NAN : s.toFloat();
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      cook.remainingSec = remaining;
      xSemaphoreGive(stateMutex);
      ok = true;
    }
  }
  http.end();
  return ok;
}

static void haPoll() {
  bool ok = haFetchClimate();
  haFetchCookState();  // optional; the climate entity alone is enough to show numbers
  haFetchGrillTemp();  // optional
  haFetchRemaining();  // optional
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  cook.haOk = ok;
  if (ok) cook.lastOkMs = millis();
  xSemaphoreGive(stateMutex);
}

static void tmPoll();  // defined below, in the standalone (ThermoMaven cloud) section
static void tmPump();
static bool tmServiceSetTarget();
static bool tmIsLive();

static TaskHandle_t haPollTaskHandle = nullptr;

// Runs on the other core so a slow or hung HA/cloud request never blocks touch/display.
static void haPollTask(void *) {
  uint32_t lastPoll = 0;
  bool first = true;
  for (;;) {
    if (cfg.tmMode == "standalone") {
      // The login/connect state machine only needs the 4s cadence, but incoming MQTT
      // data has to be drained continuously: unread TCP data keeps holding the WiFi
      // driver's RX buffers, and once they're all held the radio drops every incoming
      // frame (ARP and ping included) -- the board went deaf whenever messages arrived
      // faster than one per 4s, and the keepalive reply stuck behind that backlog
      // eventually timed the connection out.
      if (tmServiceSetTarget()) first = true;  // MQTT was dropped for it: reconnect now
      // Until live readings are flowing, step through the setup (wait for NTP, login,
      // device lookup, cert info, connect) once a second instead of one step per 4s --
      // that alone was adding ~15s before the first connect attempt after boot.
      // Only while each step is succeeding -- a real failure (bad password, cloud down)
      // goes back to the 4s pace rather than retrying against the server every second.
      bool fast = !tmIsLive() && cook.haOk;
      if (first || millis() - lastPoll >= (fast ? 1000u : 4000u)) {
        first = false;
        lastPoll = millis();
        tmPoll();
      }
      tmPump();
      vTaskDelay(pdMS_TO_TICKS(20));
    } else {
      haPoll();
      vTaskDelay(pdMS_TO_TICKS(4000));
    }
  }
}

static int lastSetCode = 0;
static String lastSetResp;

static bool haSetTarget(float newTemp) {
  lastSetCode = 0;
  lastSetResp = "";
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String token = cfg.haToken, url = cfg.haUrl + "/api/services/climate/set_temperature", entity = cfg.climateEntity;
  xSemaphoreGive(stateMutex);
  if (token.length() == 0) { lastSetResp = "no token saved"; return false; }
  HTTPClient http;
  if (!http.begin(url)) { lastSetResp = "http.begin() failed (bad URL?)"; return false; }
  http.addHeader("Authorization", "Bearer " + token);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(5000);
  JsonDocument doc;
  doc["entity_id"] = entity;
  doc["temperature"] = newTemp;
  String body;
  serializeJson(doc, body);
  int code = http.POST(body);
  lastSetCode = code;
  lastSetResp = (code > 0) ? http.getString() : http.errorToString(code);
  Serial.printf("HA set_temperature -> %d: %s\n", code, lastSetResp.c_str());
  http.end();
  return code == 200 || code == 201;
}

// ------------------------------------------------------------------ standalone (ThermoMaven
// cloud, no Home Assistant) -- WORK IN PROGRESS, see README.
//
// Reverse-engineered from djiesr/ThermoMaven-ha (the same integration this project's HA
// mode depends on): https://github.com/djiesr/ThermoMaven-ha
//
// Login and device discovery go over plain REST. Live probe readings and remote
// target-temperature control arrive over ThermoMaven's AWS IoT MQTT broker, with mutual
// TLS using a per-account client certificate. ThermoMaven hands that cert out as a
// PKCS#12 bundle encrypted with a legacy scheme (RC2-40-CBC, indefinite-length BER) that
// the ESP32's mbedTLS build can't parse -- so instead of a custom ASN.1/RC2
// implementation, the cert+key are extracted to PEM once (openssl, see README) and
// pasted into settings; everything else here (REST login/discovery, the MQTT
// connection, subscribing, and the control-message format) is fully automatic.
#define TM_APP_KEY "bcd4596f1bb8419a92669c8017bf25e8"
#define TM_APP_ID "ap4060eff28137181bd"
#define TM_API_US "https://api.iot.thermomaven.com"
#define TM_API_EU "https://api.iot.thermomaven.de"
#define TM_MQTT_BROKER_US "a2ubmaqm3a642j-ats.iot.us-west-2.amazonaws.com"
#define TM_MQTT_BROKER_EU "a2ubmaqm3a642j-ats.iot.eu-central-1.amazonaws.com"
#define TM_MQTT_PORT 8883

// The TLS handshake (mbedTLS, via WiFiClientSecure) needs a large *contiguous* heap
// block -- the precompiled Arduino-ESP32 core this project builds against fixes its SSL
// record buffers at 16KB in + 16KB out (CONFIG_MBEDTLS_SSL_VARIABLE_BUFFER_LENGTH is off
// in that prebuilt sdkconfig, and changing it would mean rebuilding the whole framework
// from source), plus more for X.509 cert parsing and the RSA private-key operation
// itself. This board has no PSRAM, and measured live on real hardware, the *shared*
// general-purpose heap's largest free block settles down to ~45KB within seconds of the
// very first HTTPS call this firmware ever makes (confirmed via max_alloc_heap in
// /debug/tmstatus) and stays there -- not a problem that creeps up over hours, just
// permanently too small for a mutual-TLS client-cert handshake once *anything* else has
// touched that heap. See tmTlsPoolInit() below for the actual fix.
#define TM_FRAGMENTED_RESTART_AFTER_MS (3UL * 60UL * 1000UL)

// Fix: give mbedTLS its own private heap, carved out of whatever's left of the general
// heap once this firmware's other fixed, one-time-only consumers (WiFi, the web server,
// LVGL, and -- the one that actually matters here -- haPollTask's own 32KB stack) have
// already taken theirs. A plain malloc() for the pool itself still comes from the shared
// heap, but multi_heap_register() then turns that block into its own independent heap
// instance that nothing else can ever allocate from or fragment afterwards --
// mbedtls_calloc/mbedtls_free are redirected to it, so every TLS session (the ThermoMaven
// REST login/device calls and the MQTT mutual-TLS handshake alike) draws from this
// private pool from then on, no matter how fragmented the general heap gets later from
// web-server strings or JSON parsing.
//
// Sized dynamically (see tmTlsPoolInit()'s caller in setup()) rather than to a fixed
// number, and carved out *after* haPollTask exists, not before: this board's single
// largest contiguous free block tops out around 70-80KB fresh after boot, and
// haPollTask's own stack needs 32KB of that (it's sized that large because the mbedTLS
// handshake itself needs the stack space -- a smaller one crashes, see the comment at its
// xTaskCreatePinnedToCore call). Reserving a fixed 80KB pool *before* that stack existed
// was tried first and starved it instead -- confirmed on real hardware via
// xTaskCreatePinnedToCore returning errCOULD_NOT_ALLOCATE_REQUIRED_MEMORY, which silently
// stopped standalone mode from ever polling at all, no crash or error message in sight.
// Letting the task claim its stack first and only then handing mbedTLS whatever's left
// avoids that fight entirely, and -- also confirmed live -- a request of exactly what's
// available (not a round number guessed in advance) is what a mutual-TLS handshake
// actually needs on this board: the same ~45KB left over after the task's stack, when it
// was still part of the fragmented general heap and had to share with the ThermoMaven
// REST calls' own buffers along the way, was not enough; the same amount, in its own
// pool where literally nothing else can land in the middle of it, is.
// tmTlsPoolFree()/tmTlsPoolMinFree() (exposed via /debug/tmstatus as tls_pool_*) show the
// real low-water mark on live hardware, in case this ever needs revisiting.
//
// mbedtls_platform_set_calloc_free() is process-wide, so this pool also serves every
// *other* mbedTLS user -- notably the WiFi driver's own WPA2 supplicant
// (CONFIG_WPA_MBEDTLS_CRYPTO=y), which runs on the WiFi task and needs mbedTLS memory for
// key handshakes, including the router's periodic group-key rekeys. Hence:
//  - a lock, since the WiFi task can preempt the poll task mid-allocation;
//  - a fallback to the general heap when the pool can't satisfy a request. Without it, a
//    rekey arriving while MQTT holds most of the pool failed, the board could no longer
//    decrypt broadcast frames (ARP included), and it dropped off the network while WiFi
//    still reported "connected".
static multi_heap_handle_t tmTlsHeap = nullptr;
static size_t tmTlsHeapBytes = 0;
static uint8_t *tmTlsBlock = nullptr;
static portMUX_TYPE tmTlsMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t tmTlsFallbackAllocs = 0;

static void *tmTlsCalloc(size_t n, size_t size) {
  if (n != 0 && size > SIZE_MAX / n) return nullptr;  // overflow guard, mirrors libc calloc()
  size_t total = n * size;
  void *p = multi_heap_malloc(tmTlsHeap, total);  // locks internally via tmTlsMux
  if (p) {
    memset(p, 0, total);
    return p;
  }
  tmTlsFallbackAllocs++;
  return heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}
static void tmTlsFree(void *p) {
  if (!p) return;
  if ((uint8_t *)p >= tmTlsBlock && (uint8_t *)p < tmTlsBlock + tmTlsHeapBytes) multi_heap_free(tmTlsHeap, p);
  else heap_caps_free(p);
}

// A fixed size, not "whatever's left": WiFi/lwIP allocate their RX/TX buffers from the
// same byte-addressable RAM at runtime, and starving them makes the board drop off the
// network. NB: MALLOC_CAP_INTERNAL also counts IRAM (32-bit access only, unusable for any
// of this), which is why sizing the pool from its largest block once left ~7KB of real RAM.
static void tmTlsPoolInit(size_t bytes) {
  void *block = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!block) return;  // leaves tmTlsHeap null -- mbedtls keeps its default allocator
  tmTlsHeapBytes = bytes;
  tmTlsHeap = multi_heap_register(block, tmTlsHeapBytes);
  if (!tmTlsHeap) { free(block); tmTlsHeapBytes = 0; return; }
  multi_heap_set_lock(tmTlsHeap, &tmTlsMux);
  tmTlsBlock = (uint8_t *)block;
  // Anything mbedTLS allocated *before* this point (e.g. the WiFi supplicant's state from
  // the initial connection) came from the general heap; tmTlsFree() routes those frees
  // back there by address, so switching allocators mid-flight is safe.
  mbedtls_platform_set_calloc_free(tmTlsCalloc, tmTlsFree);
}
static size_t tmTlsPoolFree() { return tmTlsHeap ? multi_heap_free_size(tmTlsHeap) : 0; }
static size_t tmTlsPoolMinFree() { return tmTlsHeap ? multi_heap_minimum_free_size(tmTlsHeap) : 0; }

// Amazon Root CA 1 (https://www.amazontrust.com/repository/AmazonRootCA1.pem) -- public,
// used to verify the broker's identity. Not secret, unlike the client cert/key below.
static const char *TM_AWS_ROOT_CA =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIDQTCCAimgAwIBAgITBmyfz5m/jAo54vB4ikPmljZbyjANBgkqhkiG9w0BAQsF\n"
    "ADA5MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6\n"
    "b24gUm9vdCBDQSAxMB4XDTE1MDUyNjAwMDAwMFoXDTM4MDExNzAwMDAwMFowOTEL\n"
    "MAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJv\n"
    "b3QgQ0EgMTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBALJ4gHHKeNXj\n"
    "ca9HgFB0fW7Y14h29Jlo91ghYPl0hAEvrAIthtOgQ3pOsqTQNroBvo3bSMgHFzZM\n"
    "9O6II8c+6zf1tRn4SWiw3te5djgdYZ6k/oI2peVKVuRF4fn9tBb6dNqcmzU5L/qw\n"
    "IFAGbHrQgLKm+a/sRxmPUDgH3KKHOVj4utWp+UhnMJbulHheb4mjUcAwhmahRWa6\n"
    "VOujw5H5SNz/0egwLX0tdHA114gk957EWW67c4cX8jJGKLhD+rcdqsq08p8kDi1L\n"
    "93FcXmn/6pUCyziKrlA4b9v7LWIbxcceVOF34GfID5yHI9Y/QCB/IIDEgEw+OyQm\n"
    "jgSubJrIqg0CAwEAAaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAOBgNVHQ8BAf8EBAMC\n"
    "AYYwHQYDVR0OBBYEFIQYzIU07LwMlJQuCFmcx7IQTgoIMA0GCSqGSIb3DQEBCwUA\n"
    "A4IBAQCY8jdaQZChGsV2USggNiMOruYou6r4lK5IpDB/G/wkjUu0yKGX9rbxenDI\n"
    "U5PMCCjjmCXPI6T53iHTfIUJrU6adTrCC2qJeHZERxhlbI1Bjjt/msv0tadQ1wUs\n"
    "N+gDS63pYaACbvXy8MWy7Vu33PqUXHeeE6V/Uq2V8viTO96LXFvKWlJbYK8U90vv\n"
    "o/ufQJVtMVT8QtPHRh8jrdkPSHCa2XV4cdFyQzR1bldZwgJcJmApzyMZFo6IQ6XU\n"
    "5MsI+yMRQ+hDKXJioaldXgjUkK642M4UwtBV8ob2xJNDd2ZhwLnoQdeXeGADbkpy\n"
    "rqXRfboQnoZsG4q5WTP468SQvvG5\n"
    "-----END CERTIFICATE-----\n";

struct TmState {
  bool loggedIn = false;
  bool haveDevice = false;
  bool mqttReady = false;   // subscribed to this device's own topic, ready for status pushes
  String token, userId, deviceId, deviceModel;
  String mqttClientId, userSubTopic, pubTopic;
  // The running cook, as last seen in a status report -- a target change has to quote
  // these back (same cookUuid and startClient) or the device treats it as a new cook.
  String probeColor, cookUuid, cookingMode, startClient;
};
static TmState tm;
static String tmDeviceSn;  // random per-boot, mirrors the HA integration's device_sn
static WiFiClientSecure tmTlsClient;
static PubSubClient tmMqtt(tmTlsClient);
static String tmLastErr;
// Breadcrumb for crash diagnosis: updated right before each risky step. RTC_NOINIT_ATTR
// survives a software reset/panic (though not a power cycle), so whichever step was in
// progress when the device crashed is still readable via /debug/tmstatus on the very
// next boot -- tmStageAtBoot below snapshots it before anything overwrites it. Plain
// char buffers, not String/mutex: deliberately as simple and alloc-free as possible so
// setting one can never itself be what crashes.
RTC_NOINIT_ATTR static char tmStage[40];
static char tmStageAtBoot[40];
static int tmLastResetReason = -1;
static void tmSetStage(const char *s) {
  strlcpy(tmStage, s, sizeof(tmStage));
  // Timestamped trace of the slow/rare steps (logins, handshakes, reconnects), so a
  // network dropout seen from outside can be lined up against what the poll task was
  // doing. The steady-state stages repeat every poll tick and would drown it out.
  if (strcmp(s, "poll:mqttLoop") && strcmp(s, "poll:waitingForReady") && strcmp(s, "poll:idle") &&
      strncmp(s, "callback:", 9))
    Serial.printf("[%lu] tm stage: %s\n", (unsigned long)millis(), s);
}

static bool tmIsEuropeanRegion(const String &region) {
  static const char *eu[] = {"AT", "BE", "BG", "CH", "CZ", "DE", "DK", "ES", "FI", "FR", "HU", "IE",
                             "IS", "IT", "LU", "NL", "NO", "PL", "PT", "RO", "RS", "SE", "SK", "TR", "UK"};
  for (auto c : eu)
    if (region.equalsIgnoreCase(c)) return true;
  return false;
}

static String tmApiBase() { return tmIsEuropeanRegion(cfg.tmRegion) ? TM_API_EU : TM_API_US; }

// Real wall-clock ms since epoch -- the API appears to check the request timestamp is
// current, so this needs SNTP time, not just millis() uptime. Returns 0 if not synced yet.
static bool tmEpochMs(char *out, size_t outLen) {
  time_t now = time(nullptr);
  if (now < 1700000000) return false;
  snprintf(out, outLen, "%llu000", (unsigned long long)now);
  return true;
}

static String tmNonce() {
  String s;
  for (int i = 0; i < 32; i++) s += "0123456789abcdef"[random(16)];
  return s;
}

static String tmMd5(const String &s) {
  MD5Builder md5;
  md5.begin();
  md5.add(s);
  md5.calculate();
  return md5.toString();
}

// Builds the signed x-* headers this API expects (params sorted alphabetically by key,
// which happens to be the declaration order below) and attaches them to `http`.
static bool tmAddAuthHeaders(HTTPClient &http, const String &bodyStr) {
  char ts[24];
  if (!tmEpochMs(ts, sizeof(ts))) { tmLastErr = "clock not synced yet (NTP)"; return false; }
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String token = tm.token.length() ? tm.token : String("none");
  String region = cfg.tmRegion;
  xSemaphoreGive(stateMutex);
  String nonce = tmNonce();
  String paramsStr = String("x-appId=") + TM_APP_ID + ";x-appVersion=1804;x-deviceSn=" + tmDeviceSn +
                      ";x-lang=en_US;x-nonce=" + nonce + ";x-region=" + region + ";x-timestamp=" + ts +
                      ";x-token=" + token;
  String sign = tmMd5(String(TM_APP_KEY) + "|" + paramsStr + (bodyStr.length() ? "|" + bodyStr : ""));

  http.addHeader("x-appId", TM_APP_ID);
  http.addHeader("x-appVersion", "1804");
  http.addHeader("x-deviceSn", tmDeviceSn);
  http.addHeader("x-lang", "en_US");
  http.addHeader("x-nonce", nonce);
  http.addHeader("x-region", region);
  http.addHeader("x-timestamp", ts);
  http.addHeader("x-token", token);
  http.addHeader("x-sign", sign);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("User-Agent", "okhttp/4.12.0");
  return true;
}

static String tmJsonEscape(const String &s) {
  String out;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out;
}

static bool tmLogin() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String email = cfg.tmEmail, password = cfg.tmPassword, region = cfg.tmRegion;
  xSemaphoreGive(stateMutex);
  if (email.length() == 0 || password.length() == 0) { tmLastErr = "no ThermoMaven email/password saved"; return false; }

  String body = "{\"accountName\":\"" + tmJsonEscape(email) + "\",\"accountPassword\":\"" + tmMd5(password) +
                "\",\"deviceInfo\":\"google sdk_gphone_x86_64 11\"}";

  HTTPClient http;
  if (!http.begin(tmApiBase() + "/app/account/login")) { tmLastErr = "http.begin() failed"; return false; }
  if (!tmAddAuthHeaders(http, body)) { http.end(); return false; }
  http.setTimeout(8000);
  int code = http.POST(body);
  bool ok = false;
  if (code == 200) {
    JsonDocument doc;
    String resp = http.getString();
    if (!deserializeJson(doc, resp)) {
      if (String((const char *)(doc["code"] | "")) == "0") {
        // .as<String>() rather than the (const char*)(x | "") pattern: these fields can
        // come back as JSON numbers (seen in practice for userId), which the latter
        // silently turns into "" instead of converting.
        String token = doc["data"]["token"].as<String>();
        String userId = doc["data"]["userId"].as<String>();
        ok = token.length() > 0;
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        tm.token = token;
        tm.userId = userId;
        tm.loggedIn = ok;
        xSemaphoreGive(stateMutex);
        if (!ok) tmLastErr = "login response missing token";
      } else {
        tmLastErr = "login rejected: " + resp;
      }
    } else {
      tmLastErr = "bad JSON from login";
    }
  } else {
    tmLastErr = "login HTTP " + String(code) + ": " + (code > 0 ? http.getString() : http.errorToString(code));
  }
  http.end();
  return ok;
}

// POST with an empty body, like the HA integration's "falsy body" requests -- the
// signature is computed with no body component, and no bytes are actually sent.
static bool tmPostEmpty(const String &path, JsonDocument &outDoc) {
  HTTPClient http;
  if (!http.begin(tmApiBase() + path)) { tmLastErr = "http.begin() failed"; return false; }
  if (!tmAddAuthHeaders(http, "")) { http.end(); return false; }
  http.setTimeout(8000);
  int code = http.POST((uint8_t *)nullptr, 0);
  bool ok = false;
  if (code == 200) {
    String resp = http.getString();
    if (!deserializeJson(outDoc, resp) && String((const char *)(outDoc["code"] | "")) == "0") {
      ok = true;
    } else {
      tmLastErr = "unexpected response from " + path + ": " + resp;
    }
  } else {
    tmLastErr = path + " HTTP " + String(code) + ": " + (code > 0 ? http.getString() : http.errorToString(code));
  }
  http.end();
  return ok;
}

static bool tmFetchDevices() {
  JsonDocument doc;
  if (!tmPostEmpty("/app/device/share/my/device/list", doc)) return false;
  JsonArray devices = doc["data"].as<JsonArray>();
  if (devices.isNull() || devices.size() == 0) { tmLastErr = "no devices on this ThermoMaven account"; return false; }
  JsonObject d0 = devices[0];
  // deviceId came back as a JSON number in testing against a real account, not a
  // string -- .as<String>() handles either.
  String deviceId = d0["deviceId"].as<String>();
  String deviceModel = d0["deviceModel"].as<String>();
  bool haveDevice = deviceId.length() > 0;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  tm.deviceId = deviceId;
  tm.deviceModel = deviceModel;
  tm.haveDevice = haveDevice;
  xSemaphoreGive(stateMutex);
  return haveDevice;
}

// Fetches the MQTT cert-issuance response as raw JSON text, for inspection -- a
// one-off investigative tool, not wired into regular polling. Each call to
// /app/mqtt/cert/apply hands out a short-lived cert/password, per the HA integration's
// source, so there isn't a lasting secret sitting in this response once it's old.
static bool tmFetchMqttCertRaw(String &rawOut) {
  HTTPClient http;
  if (!http.begin(tmApiBase() + "/app/mqtt/cert/apply")) { tmLastErr = "http.begin() failed"; return false; }
  if (!tmAddAuthHeaders(http, "")) { http.end(); return false; }
  http.setTimeout(8000);
  int code = http.POST((uint8_t *)nullptr, 0);
  bool ok = false;
  if (code == 200) {
    rawOut = http.getString();
    ok = true;
  } else {
    tmLastErr = "mqtt cert HTTP " + String(code) + ": " + (code > 0 ? http.getString() : http.errorToString(code));
  }
  http.end();
  return ok;
}

// Same endpoint as above, but only to read the pieces regular polling actually needs:
// the MQTT client ID and the per-user topic to subscribe to first (the cert/key
// themselves come from settings, not this response -- see the section banner above).
static bool tmFetchMqttClientInfo() {
  String raw;
  if (!tmFetchMqttCertRaw(raw)) return false;
  JsonDocument doc;
  if (deserializeJson(doc, raw) || String((const char *)(doc["code"] | "")) != "0") {
    tmLastErr = "unexpected mqtt cert response: " + raw;
    return false;
  }
  String clientId = doc["data"]["clientId"].as<String>();
  JsonArray subTopics = doc["data"]["subTopics"].as<JsonArray>();
  if (clientId.length() == 0 || subTopics.isNull() || subTopics.size() == 0) {
    tmLastErr = "mqtt cert response missing clientId/subTopics";
    return false;
  }
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  tm.mqttClientId = clientId;
  tm.userSubTopic = subTopics[0].as<String>();
  xSemaphoreGive(stateMutex);
  return true;
}

// PubSubClient callback -- runs on whichever core calls tmMqtt.loop() (the poll task,
// core 0). Handles the two message types the HA integration's source documents:
// "user:device:list" (learns this device's own topic to subscribe to) and
// "*status:report*" (the actual probe data).
static uint32_t tmMsgCount = 0, tmLastMsgMs = 0;
static unsigned tmMaxMsgLen = 0;
static char tmLastMsgType[48] = "";
static char tmLastReceipt[120] = "";
// Live readings are arriving (the device reports every couple of seconds while online).
static bool tmIsLive() { return tmLastMsgMs != 0 && millis() - tmLastMsgMs < 20000; }

static void tmMqttMessageCallback(char *topic, byte *payload, unsigned int length) {
  tmSetStage("callback:parse");
  tmMsgCount++;
  tmLastMsgMs = millis();
  if (length > tmMaxMsgLen) tmMaxMsgLen = length;
  JsonDocument doc;
  if (deserializeJson(doc, payload, length)) {
    strlcpy(tmLastMsgType, "(bad json)", sizeof(tmLastMsgType));
    return;
  }
  String cmdType = doc["cmdType"].as<String>();
  strlcpy(tmLastMsgType, cmdType.c_str(), sizeof(tmLastMsgType));

  if (cmdType == "user:device:list") {
    tmSetStage("callback:deviceList");
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    String wantId = tm.deviceId;
    xSemaphoreGive(stateMutex);
    Serial.printf("device list: want deviceId=%s, got:", wantId.c_str());
    for (JsonObject dev : doc["cmdData"]["devices"].as<JsonArray>()) Serial.printf(" %s", dev["deviceId"].as<String>().c_str());
    Serial.printf(" (len=%u)\n", length);
    for (JsonObject dev : doc["cmdData"]["devices"].as<JsonArray>()) {
      if (dev["deviceId"].as<String>() != wantId) continue;
      JsonArray pubTopics = dev["pubTopics"].as<JsonArray>();
      JsonArray devSub = dev["subTopics"].as<JsonArray>();
      String pub = (!pubTopics.isNull() && pubTopics.size()) ? pubTopics[0].as<String>() : String();
      if (pub.length() == 0 && !devSub.isNull() && devSub.size()) {
        // Fallback used by the HA integration's source when pubTopics is absent:
        // the device's own sub topic with "/sub" swapped for "/pub".
        String sub0 = devSub[0].as<String>();
        int cut = sub0.lastIndexOf("/sub");
        if (cut >= 0) pub = sub0.substring(0, cut) + "/pub";
      }
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      if (pub.length()) {
        tm.pubTopic = pub;
        tm.mqttReady = true;
      }
      xSemaphoreGive(stateMutex);
      for (JsonVariant t : devSub) tmMqtt.subscribe(t.as<String>().c_str());
      break;
    }
    return;
  }

  if (cmdType.indexOf("cmd:receipt") >= 0) {
    JsonObject cd = doc["cmdData"];
    snprintf(tmLastReceipt, sizeof(tmLastReceipt), "%s %s result=%s cmdError=%d", cd["cmdType"] | "?", cd["cmdId"] | "?",
             cd["executeResult"] | "?", cd["cmdError"] | -1);
    Serial.printf("[%lu] command receipt: %s\n", (unsigned long)millis(), tmLastReceipt);
    return;
  }

  if (cmdType.indexOf("status:report") >= 0) {
    tmSetStage("callback:statusReport");
    JsonObject cmdData = doc["cmdData"];
    if (cmdData["globalStatus"].as<String>() != "online") return;
    JsonArray probes = cmdData["probes"].as<JsonArray>();
    if (probes.isNull() || probes.size() == 0) return;
    JsonObject p0 = probes[0];
    // All temperatures arrive in tenths of a degree F; a null/missing field means the
    // probe is docked/charging, same as the "unavailable" cases elsewhere in this file.
    float current = p0["curTemperature"].isNull() ? NAN : p0["curTemperature"].as<float>() / 10.0f;
    float grill = p0["curAmbientTemperature"].isNull() ? NAN : p0["curAmbientTemperature"].as<float>() / 10.0f;
    float target = NAN;
    JsonArray setParams = p0["setParams"].as<JsonArray>();
    if (!setParams.isNull() && setParams.size() && !setParams[0]["setTemperature"].isNull())
      target = setParams[0]["setTemperature"].as<float>() / 10.0f;
    String cookState = p0["cookingState"].as<String>();
    float remaining = p0["curRemainedSec"].isNull() ? NAN : p0["curRemainedSec"].as<float>();
    String probeColor = p0["probeColor"] | "";
    String cookUuid = p0["cookUuid"] | "";
    String cookingMode = p0["cookingMode"] | "";
    String startClient = p0["startClient"] | "";
    // Probe battery is dropped from the report while the probe sits in the base.
    float probeBattery = p0["batteryValue"].isNull() ? NAN : p0["batteryValue"].as<float>();
    float baseBattery = cmdData["batteryValue"].isNull() ? NAN : cmdData["batteryValue"].as<float>();
    String baseBatteryStatus = cmdData["batteryStatus"] | "";

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    cook.probeBattery = probeBattery;
    cook.baseBattery = baseBattery;
    cook.baseBatteryStatus = baseBatteryStatus;
    if (probeColor.length()) tm.probeColor = probeColor;
    // A docked probe drops cookUuid from the report: that means no cook is running, so
    // forget the old one rather than mutate a cook that's already over.
    tm.cookUuid = cookUuid;
    tm.cookingMode = cookingMode;
    tm.startClient = startClient;
    cook.current = current;
    cook.grill = grill;
    cook.target = target;
    cook.cookState = cookState.length() ? cookState : "unknown";
    cook.remainingSec = remaining;
    cook.haOk = true;
    cook.lastOkMs = millis();
    xSemaphoreGive(stateMutex);
  }
}

// Brings the MQTT connection up: TLS identity (once), connect, subscribe to the
// per-user topic. That subscription is what makes the broker push this device's own
// topic (via a "user:device:list" message) -- tmPoll()'s !mqttReady branch just waits
// for it, retrying the whole connection if it doesn't show up in a reasonable time.
static bool tmMqttConnect() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String region = cfg.tmRegion;
  String clientId = tm.mqttClientId, userSubTopic = tm.userSubTopic;
  // Static, not local: WiFiClientSecure::setCertificate()/setPrivateKey() just store the
  // raw pointer rather than copying the PEM text, so it has to stay alive for as long as
  // tmTlsClient does -- a local String's buffer would be freed the moment this function
  // returned, leaving tmTlsClient pointing at freed heap for every later connect().
  static String tlsCert, tlsKey;
  if (tlsCert.length() == 0) tlsCert = cfg.tmClientCert;
  if (tlsKey.length() == 0) tlsKey = cfg.tmClientKey;
  xSemaphoreGive(stateMutex);
  if (tlsCert.length() == 0 || tlsKey.length() == 0) { tmLastErr = "no MQTT client cert/key saved"; return false; }
  if (clientId.length() == 0 || userSubTopic.length() == 0) { tmLastErr = "no MQTT client id/topic yet"; return false; }

  static bool tlsConfigured = false;
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  if (!tlsConfigured) {
    tmSetStage("mqttConnect:setCACert");
    tmTlsClient.setCACert(TM_AWS_ROOT_CA);
    tmSetStage("mqttConnect:setCertificate");
    tmTlsClient.setCertificate(tlsCert.c_str());
    tmSetStage("mqttConnect:setPrivateKey");
    tmTlsClient.setPrivateKey(tlsKey.c_str());
    tmMqtt.setCallback(tmMqttMessageCallback);
    tlsConfigured = true;
  }
  const char *broker = tmIsEuropeanRegion(region) ? TM_MQTT_BROKER_EU : TM_MQTT_BROKER_US;
  tmMqtt.setServer(broker, TM_MQTT_PORT);
  // PubSubClient's default keepalive is 15s -- shorter than AWS IoT Core's own 30s
  // minimum, so AWS silently overrides it anyway, and 15s leaves little slack if our
  // own loop() call is ever briefly delayed by something else on this task. A longer
  // keepalive means fewer pings and a wider margin before a drop looks like a timeout,
  // so the connection should need this (fragmentation-prone) reconnect path less often.
  tmMqtt.setKeepAlive(60);
  // How long connect() waits for CONNACK (and any later read). The default 15s made the
  // first attempt after boot, which never gets a CONNACK, cost 16.5s before the retry
  // that works; a healthy CONNACK arrives within ~2s now that RAM isn't starved.
  tmMqtt.setSocketTimeout(5);
  // Bounds the TLS socket's TCP connect and each blocking write (default 30s). A write to
  // a half-dead socket otherwise blocks for that long while holding tmMqttMutex, stalling
  // every web request that needs it. NB: this core's WiFiClientSecure::setTimeout() takes
  // *seconds* -- passing milliseconds silently sets a timeout of hours.
  tmTlsClient.setTimeout(10);
  // Force a clean socket/TLS context before every attempt, not just the first -- a
  // reconnect after the first connection later drops hit a low-level TLS error here
  // that a fresh .stop() clears up (the client's internal state apparently isn't fully
  // reset by a plain connect() alone after a prior session).
  tmTlsClient.stop();
  tmSetStage("mqttConnect:connect");
  uint32_t connectStartMs = millis();
  bool connected = tmMqtt.connect(clientId.c_str());
  tmSetStage("mqttConnect:connected");
  if (connected) tmMqtt.subscribe(userSubTopic.c_str());
  int mqttState = tmMqtt.state();
  char tlsErr[128] = {0};
  tmTlsClient.lastError(tlsErr, sizeof(tlsErr));
  xSemaphoreGive(tmMqttMutex);
  if (!connected) {
    tmLastErr = "MQTT connect failed, state=" + String(mqttState) + ", tls=" + String(tlsErr) +
                ", tls_pool_free=" + String((unsigned)tmTlsPoolFree()) + "/" + String((unsigned)tmTlsHeapBytes);
    Serial.printf("[%lu] %s (after %lums)\n", (unsigned long)millis(), tmLastErr.c_str(),
                  (unsigned long)(millis() - connectStartMs));
    return false;
  }
  return true;
}

// Belt-and-suspenders fallback on top of the dedicated TLS pool above: if the pool's own
// free space is ever driven down for real (e.g. a connection attempt that panics or
// leaves a session half-torn-down instead of cleanly erroring out, so its allocations
// never get freed) and MQTT stays disconnected because of it, restart cleanly rather
// than let tmPoll() retry forever against a pool that isn't going to recover on its own.
// WiFi credentials, the ThermoMaven login token and NVS settings all survive a reboot.
// Gated on both signals together so a plain WiFi/internet outage -- which doesn't by
// itself use up the TLS pool -- doesn't also trigger a reboot; it just keeps retrying
// for as long as it takes once the network's actually back.
static uint32_t tmLastMqttConnectedMs = 0;

static void tmFragmentationWatchdog(bool mqttConnected) {
  uint32_t now = millis();
  if (mqttConnected) {
    tmLastMqttConnectedMs = now;
    return;
  }
  if (tmLastMqttConnectedMs == 0) tmLastMqttConnectedMs = now;  // start the clock from here, not from boot
  if (now - tmLastMqttConnectedMs < TM_FRAGMENTED_RESTART_AFTER_MS) return;
  if (tmTlsPoolFree() >= tmTlsHeapBytes / 2) return;  // still over half the pool free -- keep trying
  tmSetStage("watchdog:restartFragmented");
  Serial.printf("ThermoMaven: restarting -- TLS pool exhausted (free=%u/%u) after %lus without MQTT\n",
                (unsigned)tmTlsPoolFree(), (unsigned)tmTlsHeapBytes, (unsigned long)((now - tmLastMqttConnectedMs) / 1000));
  delay(200);  // let the serial line above actually flush before the reset
  ESP.restart();
}

// Logs in, finds the device, brings MQTT up, then just pumps it -- once mqttReady is
// set (by tmMqttMessageCallback, after a device-list push arrives), status:report
// messages update `cook` directly from the callback, same as HA mode's poll does.
// How long tmPoll() has been waiting, this connection, for the broker's own
// "user:device:list" push after a successful MQTT connect -- reset to 0 whenever that
// wait isn't in progress (not connected yet, or already ready), so a wait that
// actually starts fresh each connection never inherits a stale deadline from one that
// resolved or dropped long ago.
static uint32_t tmReadyWaitStartMs = 0;

// PubSubClient::loop() handles at most one incoming packet per call, so keep calling it
// while there's more buffered (capped, so one flood can't hold the mutex for long).
static void tmPump() {
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  if (tmMqtt.connected()) {
    for (int i = 0; i < 16; i++) {
      if (!tmMqtt.loop() || !tmTlsClient.available()) break;
    }
  }
  xSemaphoreGive(tmMqttMutex);
}

static void tmPoll() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool loggedIn = tm.loggedIn, haveDevice = tm.haveDevice, mqttReady = tm.mqttReady;
  String clientId = tm.mqttClientId;
  xSemaphoreGive(stateMutex);
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  bool mqttConnected = tmMqtt.connected();
  if (mqttConnected) {
    tmSetStage("poll:mqttLoop");
    tmMqtt.loop();
  }
  xSemaphoreGive(tmMqttMutex);

  // Only arms once we're actually at the point where MQTT *should* be connected (we have
  // a client id, i.e. past login/device-discovery) -- otherwise "no account configured
  // yet" would itself look like a stuck disconnect and reboot-loop the device.
  if (clientId.length() > 0) tmFragmentationWatchdog(mqttConnected);

  bool ok;
  char tsProbe[24];
  if (!loggedIn && !tmEpochMs(tsProbe, sizeof(tsProbe))) {
    tmSetStage("poll:waitingForClock");  // request signing needs NTP time; not a failure
    ok = true;
  } else if (!loggedIn) {
    tmSetStage("poll:login");
    ok = tmLogin();
  } else if (!haveDevice) {
    tmSetStage("poll:fetchDevices");
    ok = tmFetchDevices();
  } else if (clientId.length() == 0) {
    tmSetStage("poll:fetchMqttClientInfo");
    ok = tmFetchMqttClientInfo();
  } else if (!mqttConnected) {
    tmReadyWaitStartMs = 0;  // not connected, so not waiting on a ready-push either
    // A full TLS handshake (RSA private-key op especially) needs a sizeable *contiguous*
    // heap block -- retrying every 4s left too little time for the allocator to settle
    // between attempts and a reconnect started failing on heap fragmentation rather than
    // a real connectivity problem. Back off between attempts instead of hammering it.
    // The first attempt after boot reliably gets no CONNACK (the retry right after it
    // connects in ~2s), so the first few retries go out straight away; only a run of
    // failures -- a real outage -- falls back to the slow 15s pace.
    static uint32_t lastConnectAttempt = 0;
    static int connectFailStreak = 0;
    uint32_t backoffMs = connectFailStreak < 3 ? 1000 : 15000;
    if (lastConnectAttempt == 0 || millis() - lastConnectAttempt > backoffMs) {
      // Normally always true now that TLS has its own dedicated pool (see
      // tmTlsPoolInit()) -- this just guards the one case where something upstream (a
      // half-torn-down prior session) has already eaten into it, so a doomed handshake
      // isn't started for nothing. Leaves lastConnectAttempt alone so this re-checks
      // every poll tick instead of waiting another 15s once the pool frees back up.
      if (tmTlsPoolFree() < tmTlsHeapBytes / 2) {
        tmSetStage("poll:mqttConnect:waitingForHeap");
        tmLastErr = "TLS pool low (free=" + String((unsigned)tmTlsPoolFree()) + "/" + String((unsigned)tmTlsHeapBytes) +
                    ") -- waiting for it to free up";
        ok = true;
      } else {
        tmSetStage("poll:mqttConnect");
        ok = tmMqttConnect();
        connectFailStreak = ok ? 0 : connectFailStreak + 1;
        lastConnectAttempt = millis();  // from the end of the attempt, however long it took
      }
    } else {
      ok = true;  // backing off, not actually failing
    }
  } else if (!mqttReady) {
    // Per ThermoMaven's own protocol (confirmed against djiesr/ThermoMaven-ha and
    // kingchddg901/ha-thermomaven, both of which just subscribe and wait): the broker
    // pushes "user:device:list" on its own once this client subscribes to its per-user
    // topic, which tmMqttConnect() already did at connect time -- no REST call needed.
    // An earlier version of this code "nudged" the broker with a second, independent
    // REST TLS session running alongside the resident MQTT one, which required
    // squeezing the dedicated TLS pool's headroom down so far that WiFi/LWIP's own
    // (general-heap) allocations started failing and the board dropped off the network
    // entirely. If the push hasn't arrived after a generous wait, the most likely cause
    // is a dropped/lost SUBACK or publish, not a broker that needs asking twice -- so
    // just disconnect and let the normal reconnect path (which re-subscribes) try again,
    // rather than ever opening a second TLS session on top of this one.
    if (tmReadyWaitStartMs == 0) tmReadyWaitStartMs = millis();
    // Only a connection that has delivered *nothing useful* is presumed broken -- status
    // reports can arrive on the per-user topic without the device-list push, and killing a
    // connection that's delivering live readings just blanks the screen for nothing.
    // Deliberately cook.lastOkMs (set only by an actual status:report, see above), not
    // tmLastMsgMs (set by *any* message): a device-list reply that arrived but didn't
    // match our deviceId still bumps tmLastMsgMs, which used to satisfy this check forever
    // on just that one message and left the connection stuck in this branch permanently,
    // never reaching the reconnect below.
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    uint32_t lastOkMs = cook.lastOkMs;
    xSemaphoreGive(stateMutex);
    bool heardSinceWaitStart = lastOkMs != 0 && (int32_t)(lastOkMs - tmReadyWaitStartMs) >= 0;
    if (!heardSinceWaitStart && millis() - tmReadyWaitStartMs > 45000) {
      tmSetStage("poll:readyTimeout:reconnecting");
      xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
      tmMqtt.disconnect();
      xSemaphoreGive(tmMqttMutex);
      tmReadyWaitStartMs = 0;
      ok = true;
    } else {
      tmSetStage("poll:waitingForReady");
      ok = true;  // waiting on the broker's own push, not actually failing
    }
  } else {
    tmReadyWaitStartMs = 0;  // ready (or not yet past login/device/client-id) -- nothing to wait on
    tmSetStage("poll:idle");
    ok = true;
  }
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  cook.haOk = ok;
  if (ok) cook.lastOkMs = millis();
  xSemaphoreGive(stateMutex);
}

// Target changes go through the signed REST endpoint app/command/send, the same write
// path the official app uses (per kingchddg901/ha-thermomaven's PROTOCOL.md); a REST 200
// only means the server queued it, the device's own "device:cmd:receipt" arrives later
// over MQTT. There's only RAM for one TLS session at a time, so the poll task (which owns
// the MQTT one) drops MQTT, sends the command, and lets tmPoll() reconnect right after --
// the screen just misses a few seconds of readings. The UI/web side only queues the
// request and waits for the poll task's answer.
static volatile bool tmSetPending = false;
static volatile float tmSetPendingTemp = 0;
static volatile bool tmSetResultOk = false;
static SemaphoreHandle_t tmSetDone = nullptr;
static String tmSetResult;  // written by the poll task before it gives tmSetDone

// Runs on the poll task only.
static void tmExecuteSetTarget(float newTemp) {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String deviceId = tm.deviceId, deviceModel = tm.deviceModel;
  String probeColor = tm.probeColor, cookUuid = tm.cookUuid, cookingMode = tm.cookingMode, startClient = tm.startClient;
  xSemaphoreGive(stateMutex);
  tmSetResultOk = false;
  if (deviceId.length() == 0 || deviceModel.length() == 0) { tmSetResult = "No ThermoMaven device found yet"; return; }

  // Reusing the running cook's uuid (and its startClient) changes that cook's target;
  // with no cook running, a fresh uuid starts a new manual cook at this target.
  bool mutating = cookUuid.length() > 0;
  JsonDocument doc;
  doc["deviceId"] = deviceId;
  doc["deviceType"] = "thermometer";
  doc["cmdType"] = deviceModel + ":cooking:action";
  doc["cmdId"] = tmNonce();
  JsonObject cd = doc["cmdData"].to<JsonObject>();
  cd["probeColor"] = probeColor.length() ? probeColor : String("probe1");
  cd["cookingAction"] = 1;  // START -- also how a running cook's target is changed
  cd["cookingMode"] = mutating && cookingMode.length() ? cookingMode : String("manual");
  cd["cookUuid"] = mutating ? cookUuid : tmNonce();
  String client = mutating && startClient.length() ? startClient : String("android");
  cd["startClient"] = client;
  cd["setParams"][0]["setTemperature"] = (int)lround(newTemp * 10);  // tenths of a degree F
  if (client == "device") {
    cd["cookingData"] = nullptr;  // what the app sends when changing a cook started on the base
  } else {
    JsonObject data = cd["cookingData"].to<JsonObject>();
    data["dataType"] = "manual";
    data["dataId"] = "";
    data["dataName"] = "Manual cook";
    data["dataImgUrl"] = "";
  }
  String body;
  serializeJson(doc, body);

  tmSetStage("setTarget:dropMqtt");
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  tmMqtt.disconnect();
  tmTlsClient.stop();
  xSemaphoreGive(tmMqttMutex);

  tmSetStage("setTarget:post");
  Serial.printf("[%lu] set target: %s\n", (unsigned long)millis(), body.c_str());
  HTTPClient http;
  if (!http.begin(tmApiBase() + "/app/command/send")) { tmSetResult = "http.begin() failed"; return; }
  if (!tmAddAuthHeaders(http, body)) { http.end(); tmSetResult = tmLastErr; return; }
  http.setTimeout(8000);
  int code = http.POST(body);
  String resp = code > 0 ? http.getString() : http.errorToString(code);
  http.end();
  Serial.printf("[%lu] set target -> HTTP %d: %s\n", (unsigned long)millis(), code, resp.c_str());
  tmSetStage("setTarget:done");
  if (code != 200) { tmSetResult = "HTTP " + String(code) + ": " + resp; return; }
  JsonDocument r;
  if (deserializeJson(r, resp)) { tmSetResult = "bad JSON: " + resp; return; }
  if (String(r["code"] | "") != "0") { tmSetResult = String(r["msg"] | "") + " (" + resp + ")"; return; }
  tmSetResultOk = true;
  tmSetResult = mutating ? "target sent" : "new cook started";
}

// Poll-task side: runs a queued request, if any. Returns true if it did.
static bool tmServiceSetTarget() {
  if (!tmSetPending) return false;
  tmExecuteSetTarget(tmSetPendingTemp);
  tmSetPending = false;
  if (tmSetDone) xSemaphoreGive(tmSetDone);
  return true;
}

// Called from the UI/web side (core 1). Blocks until the poll task has sent the command.
static bool tmSetTarget(float newTemp) {
  lastSetCode = 0;
  if (!tmSetDone) tmSetDone = xSemaphoreCreateBinary();
  xSemaphoreTake(tmSetDone, 0);  // clear a stale give from an earlier timed-out request
  tmSetPendingTemp = newTemp;
  tmSetPending = true;
  if (xSemaphoreTake(tmSetDone, pdMS_TO_TICKS(30000)) != pdTRUE) {
    lastSetResp = "timed out waiting for the cloud";
    return false;
  }
  lastSetResp = tmSetResult;
  lastSetCode = tmSetResultOk ? 200 : 0;
  return tmSetResultOk;
}

// ------------------------------------------------------------------ cook screen + keypad
// Scaled from the original 320x240 design (90,112,140,36) so cyd40/freenove4's bigger
// 480x320 panel gets a proportionally bigger, correctly centered target box instead of a
// small one sized for the smaller screen. Shorter than the original 44px: font 4's
// nominal bounding box has more empty space below the baseline than above it (it has no
// descenders, "170F"), which read as the number sitting high in a taller box.
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
static const Btn targetBox = {90 * W / 320, 112 * H / 240, 140 * W / 320, 36 * H / 240};
#else
// Narrower on the 2.8" screen so the battery labels either side have room.
static const Btn targetBox = {100, 114, 120, 36};
#endif
static bool keypadOpen = false;
static String keypadEntry;
static Btn kpKeys[12];
static const char *kpLabels[12] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "<-", "0", "OK"};
static Btn kpCancel = {W - 44, 4, 36, 30};

static void layoutKeypad() {
  int cols = 3, rows = 4, gap = 6;
  int gw = (W - gap * (cols + 1)) / cols;
  int top = 70 * H / 240;
  int gh = (H - top - gap * (rows + 1)) / rows;
  for (int r = 0; r < rows; r++) {
    for (int c = 0; c < cols; c++) {
      int i = r * cols + c;
      kpKeys[i] = {gap + c * (gw + gap), top + gap + r * (gh + gap), gw, gh};
    }
  }
}

static String cookStateLabel(const String &rawState, uint16_t &color) {
  String s = rawState;
  s.toLowerCase();
  if (s.indexOf("cook") >= 0) { color = C_GOOD; return "COOKING"; }
  if (s.indexOf("rest") >= 0) { color = C_WARN; return "RESTING"; }
  if (s.indexOf("done") >= 0) { color = C_GOOD; return "DONE"; }
  if (s == "unknown" || s == "unavailable" || s.length() == 0) { color = C_LABEL; return "NO COOK DATA"; }
  color = C_LABEL;
  String up = rawState;
  up.toUpperCase();
  return up;
}

static String remainingLabel(float remainingSec) {
  if (isnan(remainingSec) || remainingSec <= 0) return "Est. done: --";
  long total = lround(remainingSec);
  long h = total / 3600, m = (total % 3600) / 60;
  String out = "Est. done: ";
  if (h > 0) out += String(h) + "h " + String(m) + "m";
  else out += String(m) + "m";
  return out;
}

// Standalone mode's bottom status line: "connected" while live readings are arriving
// (status reports come every couple of seconds), otherwise a countdown -- the first
// connection after boot takes ~17-25s (login, device lookup, cert fetch, TLS handshake),
// and a target change drops the link for a few seconds. Drawn on its own strip so the
// countdown can tick once a second without redrawing the whole screen.
static void drawTmStatusLine(bool force) {
  static uint32_t downSinceMs = 0;
  static String lastText;
  bool live = tmIsLive();
  String text;
  uint16_t color;
  if (live) {
    downSinceMs = 0;
    text = "ThermoMaven connected";
    color = C_GOOD;
  } else {
    if (downSinceMs == 0) downSinceMs = millis();
    int left = 30 - (int)((millis() - downSinceMs) / 1000);
    text = left > 0 ? "Connecting to ThermoMaven... " + String(left) + "s" : String("Connecting to ThermoMaven...");
    color = C_WARN;
  }
  if (!force && text == lastText) return;
  lastText = text;
  int y = 224 * H / 240;
  tft.fillRect(0, y - 9, W, 18, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_BG);
  tft.drawString(text, W / 2, y, 2);
}

// Probe temperature colour: green while well below target, amber within cfg.warnDeg
// degrees of it, and blinking red once it's above target (compared in the tenths of a
// degree shown, so "160.0" against a 160 target isn't called over).
static bool probeBlinkOn = true;
static uint16_t probeColor(const CookStatus &s, bool &blink) {
  blink = false;
  if (isnan(s.current) || isnan(s.target)) return C_TEXT;
  long cur = lroundf(s.current * 10), tgt = lroundf(s.target * 10);
  if (cur > tgt) { blink = true; return C_BAD; }
  if (tgt - cur <= cfg.warnDeg * 10L) return C_AMBER;
  return C_GOOD;
}

// Temperatures are reported to a tenth of a degree; show them that way (font 7 has '.').
static String tempStr(float v) { return isnan(v) ? String("--") : String(v, 1); }

// Just the big probe number, so blinking doesn't repaint the whole screen.
static void drawProbeTemp(const CookStatus &s) {
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
  int colL = W / 4, y64 = 64 * H / 240;
#else
  int colL = W / 4, y64 = 67;  // must match drawCookScreen()
#endif
  bool blink;
  uint16_t color = probeColor(s, blink);
  tft.fillRect(colL - 90, y64 - 26, 180, 52, C_BG);
  if (blink && !probeBlinkOn) return;
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_BG);
  tft.drawString(tempStr(s.current), colL, y64, 7);
}

// Battery percentages (standalone mode), either side of the target box.
static bool battBlinkOn = true;  // phase of the low-battery blink
static bool battLow(float v) { return !isnan(v) && v <= 20; }
static void battLayout(int &bxL, int &bxR, int &byVal) {
  bxL = targetBox.x / 2;
  bxR = targetBox.x + targetBox.w + (W - targetBox.x - targetBox.w) / 2;
  // Match drawButtonEx()'s own text position (b.y + b.h/2) exactly, so the battery
  // percentages line up with the target box's number instead of sitting below it.
  byVal = targetBox.y + targetBox.h / 2;
}
// Just the two percentages, so blinking doesn't repaint the whole screen. 20% or below
// blinks red: in the off phase the same text is drawn in the background colour, which
// erases exactly what was drawn and nothing around it.
static void drawBattValues(const CookStatus &s) {
  int bxL, bxR, byVal;
  battLayout(bxL, bxR, byVal);
  auto pct = [](float v) { return isnan(v) ? String("--") : String((int)roundf(v)) + "%"; };
  auto pctColor = [](float v) { return isnan(v) ? C_LABEL : (battLow(v) ? (battBlinkOn ? C_BAD : C_BG) : (v <= 40 ? C_WARN : C_TEXT)); };
  // drawString()'s own per-glyph background fill only covers the string it just drew --
  // going from a wider string to a narrower one (e.g. "100%" to "--", as happens right
  // when the probe is docked to charge and its battery % briefly stops being reported)
  // leaves old glyphs behind outside the new, smaller bounding box. Clear the whole value
  // area first, wide enough for the longest possible reading ("100%").
  tft.fillRect(bxL - 55, byVal - 17, 110, 34, C_BG);
  tft.fillRect(bxR - 55, byVal - 17, 110, 34, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pctColor(s.probeBattery), C_BG);
  tft.drawString(pct(s.probeBattery), bxL, byVal, 4);
  tft.setTextColor(pctColor(s.baseBattery), C_BG);
  tft.drawString(pct(s.baseBattery), bxR, byVal, 4);
}

// True until the chosen mode has what it needs to fetch anything: standalone needs the
// ThermoMaven login and the MQTT certificate/key, Home Assistant mode needs a token.
static bool needsSetup() {
  if (cfg.tmMode == "standalone")
    return !cfg.tmEmail.length() || !cfg.tmPassword.length() || !cfg.tmClientCert.length() || !cfg.tmClientKey.length();
  return !cfg.haToken.length();
}

// Shown instead of the temperatures until the board is set up.
static void drawSetupScreen() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Almost done!", W / 2, H / 2 - 60, 4);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString("On a phone or computer on this WiFi, open:", W / 2, H / 2 - 22, 2);
  tft.setTextColor(C_GOOD, C_BG);
  tft.drawString("http://" HOSTNAME ".local", W / 2, H / 2 + 6, 4);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString("or  http://" + WiFi.localIP().toString(), W / 2, H / 2 + 36, 2);
  tft.setTextColor(C_LABEL, C_BG);
  const char *what = "and enter your ThermoMaven details.";
  if (cfg.tmMode != "standalone") what = "and enter your Home Assistant token.";
  else if (cfg.tmEmail.length() && cfg.tmPassword.length()) what = "and add the MQTT certificate and key.";
  tft.drawString(what, W / 2, H / 2 + 62, 2);
}

// Just the grill number, same reasoning as drawProbeTemp() above -- a live MQTT/HA
// update to this one field shouldn't need to repaint anything else.
static void drawGrillTemp(const CookStatus &s) {
  int colR = (3 * W) / 4;
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
  int y64 = 64 * H / 240;
#else
  int y64 = 67;
#endif
  tft.fillRect(colR - 90, y64 - 26, 180, 52, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString(tempStr(s.grill), colR, y64, 7);
}

// The ThermoMaven API has no explicit "probe is charging" field -- it just drops both
// curTemperature and batteryValue from the report while the probe sits in the base (see
// the comment on curTemperature's parsing above), so both going missing together is the
// signal to use.
static bool probeCharging(const CookStatus &s) { return isnan(s.probeBattery) && isnan(s.current); }

// "charging" label, either side of the target box -- probe left (inferred above), base
// right (reported directly as baseBatteryStatus). Hidden/shown depending on that state,
// so (unlike the fixed-text labels above it) each side needs its own explicit clear or a
// status change would leave stale text behind.
static void drawChargingLabel(const CookStatus &s) {
  int bxL, bxR, byVal;
  battLayout(bxL, bxR, byVal);
  int y = targetBox.y + targetBox.h + 8;
  tft.fillRect(bxL - 50, y - 9, 100, 18, C_BG);
  tft.fillRect(bxR - 50, y - 9, 100, 18, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_GOOD, C_BG);
  if (probeCharging(s)) tft.drawString("charging", bxL, y, 2);
  if (s.baseBatteryStatus == "charging") tft.drawString("charging", bxR, y, 2);
}

// Cook-state banner + estimated-done line. Both vary in width (state name, or appearing/
// disappearing entirely), so -- unlike the fixed-position/fixed-width redraws above --
// each clears its own fixed-width strip first rather than relying on the previous text's
// own width.
static void drawCookBanner(const CookStatus &s) {
  int y1 = 184 * H / 240, y2 = 204 * H / 240;
  tft.fillRect(0, y1 - 10, W, 20, C_BG);
  uint16_t bannerColor = C_LABEL;
  String banner = cookStateLabel(s.cookState, bannerColor);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(bannerColor, C_BG);
  tft.drawString(banner, W / 2, y1, 2);

  tft.fillRect(0, y2 - 9, W, 18, C_BG);
  String eta = remainingLabel(s.remainingSec);
  if (eta.length()) {
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(eta, W / 2, y2, 2);
  }
}

// Everything that can change while the cook screen is up, redrawn in place -- no
// tft.fillScreen() anywhere here. A live MQTT/HA feed updates one or more of these every
// couple of seconds; clearing and repainting the *whole* screen that often was visible as
// a blink on this board's bigger/slower-to-redraw panel. drawCookScreen() below still does
// the full fillScreen, but only for the static chrome around these values, and only once
// (or when the layout/theme actually changes).
static void updateCookValues(const CookStatus &snap) {
  uint16_t dot = (millis() - snap.lastOkMs < 15000) ? C_GOOD : C_BAD;
  tft.fillCircle(W - 8, 10, 4, dot);  // fixed size/position -- safe to redraw directly

  drawGrillTemp(snap);
  drawProbeTemp(snap);

  // Bold white-on-black (vs. a pastel fill/text pair) so the target stays readable
  // whether or not invert-colours is on -- a full invert just swaps black and white.
  // drawButtonEx() fills its own button area first, so this is self-clearing.
  // Font 2 left the number looking small next to the battery percentages (also font 4)
  // beside it and the big PROBE/GRILL readouts above -- 120x44 (the 2.8" boards' box) is
  // still roomy enough for font 4.
  drawButtonEx(targetBox, (isnan(snap.target) ? "--" : String((int)roundf(snap.target)) + "F").c_str(), C_ACCENT, C_BG, C_TEXT, 4);

  // Battery levels in the free space either side of the target box (standalone mode
  // only -- HA mode doesn't read them). The probe's level disappears while it's docked.
  if (cfg.tmMode == "standalone") {
    drawChargingLabel(snap);
    drawBattValues(snap);
  }

  drawCookBanner(snap);

  if (cfg.tmMode == "standalone") {
    drawTmStatusLine(true);
  } else if (!snap.haOk && millis() - snap.lastOkMs > 15000) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_BAD, C_BG);
    tft.drawString("Home Assistant unreachable", W / 2, 224 * H / 240, 1);
  } else {
    // HA mode, reachable again: clear a stale "unreachable" line left by the branch
    // above (same strip drawTmStatusLine()'s own fillRect would clear in standalone mode).
    int y = 224 * H / 240;
    tft.fillRect(0, y - 9, W, 18, C_BG);
  }
}

// Full redraw: the static chrome (labels that never change) plus updateCookValues()
// above. Needed for the first draw and whenever the layout or theme changes -- not for
// routine data updates, see updateCookValues().
static void drawCookScreen() {
  if (needsSetup()) { drawSetupScreen(); return; }
  // Snapshot the shared cook status under the mutex, then draw from the copy --
  // the poll task updates these fields from the other core.
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);

  tft.fillScreen(C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(HOSTNAME ".local  " + WiFi.localIP().toString(), 6, 4, 2);
  tft.setTextDatum(TR_DATUM);
  tft.drawString("v" FW_VERSION, W - 16, 4, 2);

  // Original design's absolute Y positions assumed H=240; scale by H/240 so cyd40/
  // freenove4's taller 320px panel spreads them out instead of bunching everything near
  // the top.
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
  int y24 = 24 * H / 240;
#else
  int y24 = 30;  // 2.8": clear of the header line above
#endif
  int colL = W / 4, colR = (3 * W) / 4;
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("PROBE (tap)", colL, y24, 2);
  tft.drawString("GRILL (tap)", colR, y24, 2);

  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("TARGET (tap)", targetBox.x + targetBox.w / 2, targetBox.y - 10, 1);

  if (cfg.tmMode == "standalone") {
    int bxL, bxR, byVal;
    battLayout(bxL, bxR, byVal);
    // Same height as "TARGET (tap)" above the box, not inside the value row below --
    // byVal now sits at the box's own vertical center (see battLayout()), which left no
    // room for a label at the old targetBox.y+10 without overlapping the value text.
    int byLabel = targetBox.y - 10;
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("PROBE BATT", bxL, byLabel, 2);
    tft.drawString("BASE BATT", bxR, byLabel, 2);
  }

  updateCookValues(snap);
}

// Tap zones over the big PROBE/GRILL numbers -- same rects drawProbeTemp()/
// drawGrillTemp() clear before redrawing them -- so tapping either number opens the
// graph, the same way tapping the target box opens the keypad.
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
static const Btn probeTapBox = {W / 4 - 90, 64 * H / 240 - 26, 180, 52};
static const Btn grillTapBox = {3 * W / 4 - 90, 64 * H / 240 - 26, 180, 52};
#else
static const Btn probeTapBox = {W / 4 - 90, 67 - 26, 180, 52};
static const Btn grillTapBox = {3 * W / 4 - 90, 67 - 26, 180, 52};
#endif
static const Btn graphBackBox = {4, 4, 70, 30};
static bool graphOpen = false;

// Full-screen line graph of probe/grill temperature history. Target has no history of
// its own (the server only reports its current value), so it's drawn as a flat dashed
// reference line instead of a third series.
static void drawGraphScreen() {
  tft.fillScreen(C_BG);
  drawButtonEx(graphBackBox, "< Back", C_LABEL, C_PANEL, C_TEXT, 2);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString("Temperature history", W / 2, 10, 2);

  int plotX = 38, plotY = 46, plotW = W - plotX - 10, plotH = H - plotY - 48;
  auto noData = [&]() {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Not enough data yet", W / 2, plotY + plotH / 2, 2);
  };
  if (histCount < 2) { noData(); return; }

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  float target = cook.target;
  xSemaphoreGive(stateMutex);

  // Y scale spans whatever probe/grill/target values were actually seen, padded a bit
  // so the line isn't drawn right on the frame.
  float lo = 1e9f, hi = -1e9f;
  bool any = false;
  for (int i = 0; i < histCount; i++) {
    const HistSample &s = histAt(i);
    float p = histDec(s.probe), g = histDec(s.grill);
    if (!isnan(p)) { lo = min(lo, p); hi = max(hi, p); any = true; }
    if (!isnan(g)) { lo = min(lo, g); hi = max(hi, g); any = true; }
  }
  if (!isnan(target)) { lo = min(lo, target); hi = max(hi, target); any = true; }
  if (!any) { noData(); return; }
  if (hi - lo < 10) { float mid = (hi + lo) / 2; lo = mid - 5; hi = mid + 5; }  // flat run: give it headroom
  float pad = (hi - lo) * 0.08f;
  lo -= pad; hi += pad;

  uint32_t oldestSec = histAt(0).sec, newestSec = histAt(histCount - 1).sec;
  uint32_t span = max((uint32_t)1, newestSec - oldestSec);
  auto px = [&](uint32_t sec) { return plotX + (int)((float)(sec - oldestSec) / span * plotW); };
  auto py = [&](float v) { return plotY + plotH - (int)((v - lo) / (hi - lo) * plotH); };

  tft.drawRect(plotX, plotY, plotW, plotH, C_LABEL);

  // Temperature axis: hi/mid/lo gridlines with their value, faint so the two data lines
  // stay the thing the eye catches.
  tft.setTextDatum(MR_DATUM);
  for (int i = 0; i <= 2; i++) {
    float v = hi - (hi - lo) * i / 2.0f;
    int gy = py(v);
    if (i > 0 && i < 2) tft.drawFastHLine(plotX, gy, plotW, C_PANEL);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(String((int)roundf(v)), plotX - 4, gy, 1);
  }

  // Clock axis: oldest/middle/newest sample, same reasoning. Needs NTP synced (see
  // histSample()) -- every stored sample already has a real epoch second, so no check
  // needed here.
  // Left/right-aligned at the two ends (a centered label there would run off the plot
  // edge) -- only the middle one is actually centered on its gridline.
  for (int i = 0; i <= 2; i++) {
    uint32_t sec = oldestSec + span * i / 2;
    int gx = px(sec);
    if (i > 0 && i < 2) tft.drawFastVLine(gx, plotY, plotH, C_PANEL);
    tft.setTextDatum(i == 0 ? TL_DATUM : (i == 2 ? TR_DATUM : TC_DATUM));
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(clockLabel(sec), gx, plotY + plotH + 4, 1);
  }

  if (!isnan(target)) {
    int ty = py(target);
    for (int dx = plotX; dx < plotX + plotW; dx += 8) tft.drawFastHLine(dx, ty, 4, C_LABEL);
  }

  auto drawSeries = [&](bool grill, uint16_t color) {
    int lastX = -1, lastY = -1;
    for (int i = 0; i < histCount; i++) {
      const HistSample &s = histAt(i);
      float v = histDec(grill ? s.grill : s.probe);
      if (isnan(v)) { lastX = -1; continue; }  // gap -- don't draw a line across it
      int x = px(s.sec), y = py(v);
      if (lastX >= 0) tft.drawLine(lastX, lastY, x, y, color);
      lastX = x; lastY = y;
    }
  };
  drawSeries(false, TFT_ORANGE);
  drawSeries(true, TFT_CYAN);

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_ORANGE, C_BG);
  tft.drawString("PROBE", plotX, plotY + plotH + 18, 2);
  tft.setTextColor(TFT_CYAN, C_BG);
  tft.drawString("GRILL", plotX + 80, plotY + plotH + 18, 2);
}

static void openGraph() {
  graphOpen = true;
  drawGraphScreen();
}

static void closeGraph() {
  graphOpen = false;
  drawCookScreen();
}

static void handleGraphTap(int x, int y) {
  if (hit(graphBackBox, x, y)) closeGraph();
}

static void drawKeypad() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  String shown = keypadEntry.length() ? keypadEntry : "--";
  tft.drawString(shown + " F", W / 2, 34, 6);
  drawButton(kpCancel, "X", C_BAD);
  for (int i = 0; i < 12; i++) {
    uint16_t c = (i == 9 || i == 11) ? C_WARN : C_TEXT;
    drawButton(kpKeys[i], kpLabels[i], c);
  }
}

static void openKeypad() {
  keypadOpen = true;
  keypadEntry = "";
  layoutKeypad();
  drawKeypad();
}

static void closeKeypad() {
  keypadOpen = false;
  drawCookScreen();
}

static void handleKeypadTap(int x, int y) {
  if (hit(kpCancel, x, y)) { closeKeypad(); return; }
  for (int i = 0; i < 12; i++) {
    if (!hit(kpKeys[i], x, y)) continue;
    const char *lbl = kpLabels[i];
    if (strcmp(lbl, "<-") == 0) {
      if (keypadEntry.length()) keypadEntry.remove(keypadEntry.length() - 1);
    } else if (strcmp(lbl, "OK") == 0) {
      if (keypadEntry.length()) {
        float t = keypadEntry.toFloat();
        t = constrain(t, 32, 212);  // the ThermoMaven server rejects anything above 212.0F
        showMessage("Setting target...", String((int)t) + " F");
        bool ok = (cfg.tmMode == "standalone") ? tmSetTarget(t) : haSetTarget(t);
        if (ok) {
          // Show the new target straight away instead of waiting for the next status
          // report to confirm it (standalone mode's link takes a few seconds to come back).
          xSemaphoreTake(stateMutex, portMAX_DELAY);
          cook.target = (int)t;
          xSemaphoreGive(stateMutex);
        }
        showMessage(ok ? "Target updated" : "Could not set target", ok ? "" : (lastSetCode ? "HTTP " + String(lastSetCode) : String("")), ok ? "" : lastSetResp.substring(0, 60), ok ? C_GOOD : C_BAD);
        delay(ok ? 900 : 2200);
      }
      closeKeypad();
      return;
    } else {
      if (keypadEntry.length() < 3) keypadEntry += lbl;
    }
    drawKeypad();
    return;
  }
}

static void handleCookTap(int x, int y) {
  if (needsSetup()) return;  // setup prompt on screen, no target box
  if (hit(probeTapBox, x, y) || hit(grillTapBox, x, y)) { openGraph(); return; }
  if (hit(targetBox, x, y)) openKeypad();
}

// ------------------------------------------------------------------ WiFi + LVGL glue
static lv_disp_draw_buf_t lvDrawBuf;
static lv_color_t lvPixels[W * 10];
static bool wifiUp = false;
static bool pickerOpen = false;
static bool servicesUp = false;
static lv_indev_drv_t indevDrv;

static void lvFlush(lv_disp_drv_t *disp, const lv_area_t *a, lv_color_t *colors) {
  uint32_t w = a->x2 - a->x1 + 1, h = a->y2 - a->y1 + 1;
  tft.setSwapBytes(true);
  tft.pushImage(a->x1, a->y1, w, h, (uint16_t *)&colors->full);
  tft.setSwapBytes(false);
  lv_disp_flush_ready(disp);
}

static void lvTouch(lv_indev_drv_t *, lv_indev_data_t *data) {
  int x, y;
  if (touchXY(x, y)) {
    data->state = LV_INDEV_STATE_PR;
    data->point.x = x;
    data->point.y = y;
  } else {
    data->state = LV_INDEV_STATE_REL;
  }
}

// ------------------------------------------------------------------ web page (settings + OTA)
static WebServer web(80);

static String htmlEscape(const String &s) {
  String o;
  o.reserve(s.length() + 8);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '&') o += "&amp;";
    else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

static String htmlHead(const String &title) {
  String html;
  // The page follows the screen's light/dark setting; its button switches both.
  html += String("<!doctype html><html") + (cfg.lightTheme ? " data-theme='light'" : "") +
          "><head><meta charset='utf-8'>"
          "<link rel='icon' href='/favicon.ico'>"
          "<meta name='viewport' content='width=device-width,initial-scale=1'>"
          "<title>" + title + "</title><style>"
          ":root{--bg:#11151c;--fg:#e6e9ef;--muted:#9aa3b2;--panel:#1a2029;--line:#2c3440;--link:#2aa8ec}"
          "[data-theme=light]{--bg:#f4f6f9;--fg:#1b2330;--muted:#5b6575;--panel:#fff;--line:#cfd6e0;--link:#0b74b8}"
          "body{font:16px/1.5 system-ui,sans-serif;background:var(--bg);color:var(--fg);margin:0;padding:16px}"
          "main{max-width:480px;margin:0 auto;position:relative}"
          "h1{font-size:20px}label{display:block;margin-top:14px;color:var(--muted);font-size:13px}"
          ".muted{color:var(--muted);font-size:13px}"
          "input[type=text],input[type=password],input[type=number],textarea,select{width:100%;box-sizing:border-box;padding:8px;margin-top:4px;"
          "border:1px solid var(--line);border-radius:6px;background:var(--panel);color:var(--fg)}"
          "textarea{font-family:monospace;font-size:12px}"
          "button,input[type=submit]{margin-top:16px;padding:10px 16px;border:0;border-radius:6px;"
          "background:#2aa8ec;color:#06202d;font-weight:600;cursor:pointer}"
          "button.theme{position:absolute;top:0;right:0;margin:0;padding:6px 10px;font-size:13px;"
          "background:var(--panel);color:var(--fg);border:1px solid var(--line)}"
          ".row{display:flex;align-items:center;gap:8px;margin-top:10px}"
          ".row input{width:auto}"
          ".card{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:14px;margin-top:16px}"
          "a{color:var(--link)}</style></head><body><main>"
          "<form method='post' action='/theme'><button class='theme'>" +
          String(cfg.lightTheme ? "Dark screen" : "Light screen") + "</button></form>";
  return html;
}

// Set by /theme so loop() repaints the screen in the new colours straight away.
static volatile bool screenThemeChanged = false;

static void handleTheme() {
  cfg.lightTheme = !cfg.lightTheme;
  prefs.begin("thermomaven", false);
  prefs.putBool("light", cfg.lightTheme);
  prefs.end();
  screenThemeChanged = true;
  String back = web.header("Referer");
  web.sendHeader("Location", back.length() ? back : String("/"));
  web.send(303);
}

static void handleRoot() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);
  String haState = snap.haOk ? "OK" : "not reachable";
  bool standalone = cfg.tmMode == "standalone";
  String html;
  html.reserve(4096);
  html += htmlHead("ThermoMaven Display");
  html += "<h1>ThermoMaven Display</h1>";
  html += "<div class='card'>WiFi: " + htmlEscape(WiFi.SSID()) + " (" + WiFi.localIP().toString() + ")<br>";
  if (standalone) html += String("ThermoMaven: ") + (tmIsLive() ? "connected" : "connecting...") + "<br>";
  else html += "Home Assistant: " + haState + "<br>";
  html += "Probe / target: " + (isnan(snap.current) ? String("--") : String(snap.current, 1)) + " / " +
          (isnan(snap.target) ? String("--") : String(snap.target, 1)) + " &deg;F<br>";
  html += "Grill temp: " + (isnan(snap.grill) ? String("--") : String(snap.grill, 1)) + " &deg;F<br>";
  if (standalone) {
    auto pct = [](float v) { return isnan(v) ? String("--") : String((int)roundf(v)) + "%"; };
    html += "Battery: probe " + pct(snap.probeBattery) + ", base " + pct(snap.baseBattery) +
            (snap.baseBatteryStatus == "charging" ? String(" (charging)") : String("")) + "<br>";
  }
  html += "Cooking state: " + htmlEscape(snap.cookState) + "<br>";
  String eta = remainingLabel(snap.remainingSec);
  html += (eta.length() ? htmlEscape(eta) : String("Est. done: --")) + "<br>";
  html += "Firmware v" FW_VERSION "</div>";
  html += "<p><a href='/graph'>Temperature graph</a></p>";

  html += "<form method='POST' action='/settings'><input type='hidden' name='formSave' value='1'>";
  html += "<label>Data source</label><select name='mode' id='mode' onchange=\"document.getElementById('haF').style.display="
          "this.value=='ha'?'':'none';document.getElementById('tmF').style.display=this.value=='ha'?'none':''\">"
          "<option value='ha'" + String(cfg.tmMode == "ha" ? " selected" : "") + ">Home Assistant</option>"
          "<option value='standalone'" + String(standalone ? " selected" : "") +
          ">Standalone (ThermoMaven cloud)</option></select>";
  // Only the selected mode's fields are shown. Hidden fields are still submitted
  // unchanged, and the blank-means-keep rules in handleSettingsPost() protect secrets.
  html += String("<div id='haF'") + (standalone ? " style='display:none'" : "") + ">";
  html += "<label>Home Assistant base URL</label><input type='text' name='haUrl' value='" + htmlEscape(cfg.haUrl) + "'>";
  html += "<label>Long-lived access token (leave blank to keep the current one)</label>"
          "<input type='password' name='haTok' placeholder='" + String(cfg.haToken.length() ? "(unchanged)" : "paste a token") + "'>";
  html += "<label>Climate entity id</label><input type='text' name='climEnt' value='" + htmlEscape(cfg.climateEntity) + "'>";
  html += "<label>Cooking-state sensor entity id (optional)</label><input type='text' name='cookEnt' value='" + htmlEscape(cfg.cookStateEntity) + "'>";
  html += "<label>Grill temp sensor entity id (optional)</label><input type='text' name='grillEnt' value='" + htmlEscape(cfg.grillEntity) + "'>";
  html += "<label>Remaining cook time sensor entity id, in seconds (optional)</label><input type='text' name='remEnt' value='" + htmlEscape(cfg.remainingEntity) + "'>";
  html += String("</div><div id='tmF'") + (standalone ? "" : " style='display:none'") + ">";
  html += "<label>ThermoMaven account email</label>"
          "<input type='text' name='tmEmail' value='" + htmlEscape(cfg.tmEmail) + "'>";
  html += "<label>ThermoMaven account password (leave blank to keep the current one)</label>"
          "<input type='password' name='tmPass' placeholder='" + String(cfg.tmPassword.length() ? "(unchanged)" : "") + "'>";
  html += "<label>ThermoMaven account region (e.g. US, UK, DE)</label><input type='text' name='tmRegion' value='" + htmlEscape(cfg.tmRegion) + "'>";
  // One-tap certificate setup: the board downloads the account's certificate bundle
  // (/tmcert/p12), the browser unpacks it with node-forge (its old RC2 encryption is
  // something the ESP32's mbedTLS can't read) and saves the PEM cert and key back here.
  html += "<label>MQTT certificate and key (" +
          String(cfg.tmClientCert.length() && cfg.tmClientKey.length() ? "saved" : "not set") + ")</label>"
          "<button type='button' id='certBtn' onclick='autoCert()' style='margin-top:6px'>Get certificate automatically</button>"
          "<div id='certMsg' class='muted' style='margin-top:6px'>Save your email and password first. "
          "Needs internet access in this browser.</div>";
  html += R"JS(<script>
function autoCert(){
  var m=document.getElementById('certMsg'),b=document.getElementById('certBtn');
  function say(t){m.textContent=t}
  b.disabled=true;say('Downloading the certificate from ThermoMaven...');
  var lib=window.forge?Promise.resolve():new Promise(function(ok,bad){var s=document.createElement('script');
    s.src='https://cdn.jsdelivr.net/npm/node-forge@1.3.1/dist/forge.min.js';s.onload=ok;
    s.onerror=function(){bad(new Error('could not load the converter (no internet in this browser?)'))};document.head.appendChild(s)});
  Promise.all([fetch('/tmcert/p12').then(function(r){return r.json()}),lib]).then(function(a){
    var j=a[0];if(!j.ok)throw new Error(j.error||'download failed');
    say('Converting...');
    var p12=forge.pkcs12.pkcs12FromAsn1(forge.asn1.fromDer(forge.util.decode64(j.p12),{strict:false}),false,j.password);
    var cb=p12.getBags({bagType:forge.pki.oids.certBag})[forge.pki.oids.certBag]||[];
    var kb=(p12.getBags({bagType:forge.pki.oids.pkcs8ShroudedKeyBag})[forge.pki.oids.pkcs8ShroudedKeyBag]||[])
      .concat(p12.getBags({bagType:forge.pki.oids.keyBag})[forge.pki.oids.keyBag]||[]);
    if(!cb.length||!kb.length)throw new Error('no certificate or key in the bundle');
    var cert=forge.pki.certificateToPem(cb[0].cert);
    var key=forge.pki.privateKeyInfoToPem(forge.pki.wrapRsaPrivateKey(forge.pki.privateKeyToAsn1(kb[0].key)));
    say('Saving...');
    return fetch('/settings',{method:'POST',body:new URLSearchParams({tmCert:cert,tmKey:key})});
  }).then(function(){say('Certificate saved. Reloading...');setTimeout(function(){location.reload()},1500)})
  .catch(function(e){say('Could not get the certificate: '+e.message);b.disabled=false});
}
</script>)JS";
  html += "<details style='margin-top:10px'><summary class='muted'>Or paste them by hand</summary>";
  html += "<label>MQTT client certificate, PEM (one-time setup, see README) -- leave blank to keep the current one"
          " (" + String(cfg.tmClientCert.length() ? "saved" : "not set") + ")</label>"
          "<textarea name='tmCert' rows='6' placeholder='-----BEGIN CERTIFICATE-----'></textarea>";
  html += "<label>MQTT client private key, PEM -- leave blank to keep the current one"
          " (" + String(cfg.tmClientKey.length() ? "saved" : "not set") + ")</label>"
          "<textarea name='tmKey' rows='6' placeholder='-----BEGIN PRIVATE KEY-----'></textarea></details>";
  html += "</div>";
  html += "<div class='row'><input type='checkbox' name='flip' id='flip'" + String(cfg.flipped ? " checked" : "") + "><label for='flip' style='margin:0'>Rotate screen 180&deg;</label></div>";
  html += "<div class='row'><input type='checkbox' name='inv' id='inv'" + String(cfg.invertColors ? " checked" : "") + "><label for='inv' style='margin:0'>Invert colours</label></div>";
  html += "<label>Probe turns amber within this many degrees below target (green further below, blinking red above target)</label>"
          "<input type='number' name='warnDeg' min='0' max='200' value='" + String(cfg.warnDeg) + "'>";
  html += "<label>Time zone (for the graph's clock labels only; daylight saving applies itself)</label>"
          "<select name='tz'>";
  for (int i = 0; i < TZ_OPTION_COUNT; i++) {
    html += "<option value='" + String(i) + "'" + (i == cfg.tzIndex ? " selected" : "") +
            ">" + TZ_OPTIONS[i].label + "</option>";
  }
  html += "</select>";
  html += "<input type='submit' value='Save'></form>";

  html += "<form method='POST' action='/recalibrate' onsubmit=\"return confirm('Restart and recalibrate the touch screen now?')\">"
          "<button type='submit'>Recalibrate touch</button></form>";
#ifdef BOARD_FREENOVE4
  // This board's panel has no MISO/SDO line wired (confirmed against the reference
  // CYD-PhotoFrame project's own freenove4 pinout) -- readRect() can't read anything back,
  // so the screen mirror would just be solid black. Hide it rather than offer a broken link.
  html += "<p><a href='/update'>Firmware update (OTA)</a></p>"
          "<p class='muted'>Screen mirror isn't available on this board (its panel has no "
          "readback wire).</p>";
#else
  html += "<p><a href='/update'>Firmware update (OTA)</a>"
          " &middot; <a href='/share'>Share screen (social media)</a> &middot; <a href='/screen.bmp'>Raw screen mirror</a>"
          "</p>";
#endif
  if (standalone) html += "<p><a href='/debug/tmlogin'>Test ThermoMaven cloud login</a></p>";
  html += "</main></body></html>";
  web.send(200, "text/html", html);
}

static void handleSettingsPost() {
  bool modeChanged = false;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  if (web.hasArg("haUrl")) cfg.haUrl = web.arg("haUrl");
  if (web.hasArg("haTok") && web.arg("haTok").length()) cfg.haToken = web.arg("haTok");
  if (web.hasArg("climEnt")) cfg.climateEntity = web.arg("climEnt");
  if (web.hasArg("cookEnt")) cfg.cookStateEntity = web.arg("cookEnt");
  if (web.hasArg("grillEnt")) cfg.grillEntity = web.arg("grillEnt");
  if (web.hasArg("remEnt")) cfg.remainingEntity = web.arg("remEnt");
  if (web.hasArg("mode")) {
    String newMode = web.arg("mode");
    if (newMode != cfg.tmMode) {
      tm = TmState();  // mode switch -- force a fresh login next poll
      modeChanged = true;
    }
    cfg.tmMode = newMode;
  }
  // Blank-guarded like tmPass/tmCert/tmKey below: an empty field means "leave it alone",
  // not "clear it" -- a settings POST that omits these for whatever reason shouldn't be
  // able to wipe a saved email/region (same class of bug as the flip/invert checkboxes).
  if (web.hasArg("tmEmail") && web.arg("tmEmail").length()) cfg.tmEmail = web.arg("tmEmail");
  if (web.hasArg("tmPass") && web.arg("tmPass").length()) cfg.tmPassword = web.arg("tmPass");
  if (web.hasArg("tmRegion") && web.arg("tmRegion").length()) cfg.tmRegion = web.arg("tmRegion");
  if (web.hasArg("tmCert") && web.arg("tmCert").length()) cfg.tmClientCert = web.arg("tmCert");
  if (web.hasArg("tmKey") && web.arg("tmKey").length()) cfg.tmClientKey = web.arg("tmKey");
  if (web.hasArg("warnDeg") && web.arg("warnDeg").length()) cfg.warnDeg = constrain(web.arg("warnDeg").toInt(), 0, 200);
  if (web.hasArg("tz") && web.arg("tz").length()) cfg.tzIndex = constrain(web.arg("tz").toInt(), 0, TZ_OPTION_COUNT - 1);
  // Only touch these when the real settings form was submitted (it carries this hidden
  // marker) -- an absent checkbox field is indistinguishable from an unchecked one, so a
  // one-off POST of just e.g. "mode=standalone" (as used for testing) would otherwise
  // silently turn flip/invert off every time, which is exactly what happened overnight.
  if (web.hasArg("formSave")) {
    cfg.flipped = web.hasArg("flip");
    cfg.invertColors = web.hasArg("inv");
  }
  xSemaphoreGive(stateMutex);
  if (modeChanged) {
    // Switching modes leaves any open MQTT socket pointed at the wrong (or no longer
    // polled) backend -- drop it explicitly rather than leaking a connection until reboot.
    xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
    tmMqtt.disconnect();
    xSemaphoreGive(tmMqttMutex);
  }
  settingsSave();
  applyTimezone();
  applyRotation();
  applyInversion();
  if (!keypadOpen) drawCookScreen();
  web.sendHeader("Location", "/");
  web.send(303);
}

static void handleRecalibrate() {
  prefs.begin("thermomaven", false);
  prefs.remove("aff");
  prefs.end();
  web.send(200, "text/plain", "Restarting to recalibrate touch...");
  delay(500);
  ESP.restart();
}

// Diagnostic: exercises the exact same haSetTarget() path the keypad uses, so a
// failure can be reproduced from curl without touching the physical screen.
static void handleDebugSetTemp() {
  if (!web.hasArg("temp")) { web.send(400, "text/plain", "missing ?temp="); return; }
  float t = web.arg("temp").toFloat();
  if (cfg.tmMode == "standalone") {
    bool ok = tmSetTarget(t);
    web.send(200, "text/plain", "ok=" + String(ok ? "1" : "0") + "\nresp=" + lastSetResp + "\n");
    return;
  }
  bool ok = haSetTarget(t);
  String out = "ok=" + String(ok ? "1" : "0") + "\ncode=" + String(lastSetCode) + "\nresp=" + lastSetResp +
               "\nurl=" + cfg.haUrl + "/api/services/climate/set_temperature" +
               "\nentity=" + cfg.climateEntity + "\ntoken_len=" + String(cfg.haToken.length());
  web.send(200, "text/plain", out);
}

// Diagnostic for standalone mode: forces a fresh login + device lookup against the
// ThermoMaven cloud right now, and reports exactly what happened. Lets the account
// setup be checked from curl/a browser without waiting for the next poll cycle.
// Read-only snapshot of standalone mode's live state -- unlike /debug/tmlogin, this
// doesn't reset or reconnect anything, so it's safe to poll repeatedly while watching
// the background poll task make progress (or not) on its own.
static void handleDebugTmStatus() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String deviceId = tm.deviceId, clientId = tm.mqttClientId, subTopic = tm.userSubTopic, pubTopic = tm.pubTopic;
  bool loggedIn = tm.loggedIn, haveDevice = tm.haveDevice, mqttReady = tm.mqttReady;
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  bool mqttConnected = tmMqtt.connected();
  int mqttState = tmMqtt.state();
  xSemaphoreGive(tmMqttMutex);
  String out = "logged_in=" + String(loggedIn ? "1" : "0") + "\nhave_device=" + String(haveDevice ? "1" : "0") +
               "\ndevice_id=" + deviceId + "\nmqtt_client_id=" + clientId + "\nmqtt_sub_topic=" + subTopic +
               "\nmqtt_connected=" + String(mqttConnected ? "1" : "0") + "\nmqtt_state=" + String(mqttState) +
               "\nmqtt_pub_topic=" + pubTopic + "\nmqtt_ready=" + String(mqttReady ? "1" : "0") +
               "\ncook_haOk=" + String(snap.haOk ? "1" : "0") + "\ncook_current=" + String(snap.current) +
               "\ncook_target=" + String(snap.target) + "\ncook_state=" + snap.cookState +
               "\ncook_last_ok_ms_ago=" + String(millis() - snap.lastOkMs) +
               // Byte-addressable RAM only: ESP.getFreeHeap()/getMaxAllocHeap() also count
               // ~45KB of IRAM that malloc, WiFi and lwIP can't use, which hid a near-empty heap.
               "\nfree_heap=" + String((unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT)) +
               "\nmax_alloc_heap=" + String((unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)) +
               "\nmin_free_heap_ever=" + String((unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT)) +
               "\npoll_stack_unused_min=" +
               String(haPollTaskHandle ? (unsigned)uxTaskGetStackHighWaterMark(haPollTaskHandle) : 0u) +
               "\nwifi_rssi=" + String(WiFi.RSSI()) +
               "\nmqtt_msgs=" + String(tmMsgCount) + "\nmqtt_max_msg_len=" + String(tmMaxMsgLen) +
               "\nmqtt_last_msg_type=" + String(tmLastMsgType) +
               "\ncook_uuid=" + tm.cookUuid + "\ncook_mode=" + tm.cookingMode + "\ncook_start_client=" + tm.startClient +
               "\nprobe_color=" + tm.probeColor + "\nlast_cmd_receipt=" + String(tmLastReceipt) +
               "\nmqtt_last_msg_ms_ago=" + String(tmLastMsgMs ? millis() - tmLastMsgMs : 0) +
               "\ntls_pool_free=" + String((unsigned)tmTlsPoolFree()) + "/" + String((unsigned)tmTlsHeapBytes) +
               "\ntls_pool_min_free=" + String((unsigned)tmTlsPoolMinFree()) +
               "\ntls_pool_fallback_allocs=" + String((unsigned long)tmTlsFallbackAllocs) +
               "\npsram_size=" + String(ESP.getPsramSize()) + "\nfree_psram=" + String(ESP.getFreePsram()) +
               "\nuptime_ms=" + String(millis()) +
               "\nstage_now=" + String(tmStage) + "\nstage_at_last_boot=" + String(tmStageAtBoot) +
               "\nreset_reason=" + String(tmLastResetReason) +
               "\nlast_error=" + tmLastErr;
  web.send(200, "text/plain", out);
}

// Investigative: memory by capability class plus real malloc() probes at the sizes lwIP
// needs for outgoing TCP segments, and an N-byte send in chunks of a given size -- to pin
// down why any response bigger than one TCP segment stalls the network stack.
// Raw readRect() values for one screen row, x0..x1 -- for working out a panel's readback
// quirks (see handleScreenBmp). /debug/rawpix?y=60&x0=0&x1=40
static void handleDebugRawPix() {
  int y = web.arg("y").toInt(), x0 = web.arg("x0").toInt(), x1 = web.arg("x1").toInt();
  x0 = constrain(x0, 0, W - 1);
  x1 = constrain(x1, x0, min(W - 1, x0 + 63));
  uint16_t px[64];
  tft.readRect(x0, constrain(y, 0, H - 1), x1 - x0 + 1, 1, px);
  String out;
  char b[8];
  for (int i = 0; i <= x1 - x0; i++) { snprintf(b, sizeof(b), "%04X ", px[i]); out += b; }
  web.send(200, "text/plain", out);
}

static void handleDebugMem() {
  String out;
  const struct { const char *name; uint32_t caps; } classes[] = {
      {"internal", MALLOC_CAP_INTERNAL}, {"8bit", MALLOC_CAP_8BIT}, {"dma", MALLOC_CAP_DMA},
      {"default", MALLOC_CAP_DEFAULT}, {"internal_8bit", MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT}};
  for (auto &c : classes)
    out += String(c.name) + ": free=" + String((unsigned)heap_caps_get_free_size(c.caps)) +
           " largest=" + String((unsigned)heap_caps_get_largest_free_block(c.caps)) + "\n";
  const size_t probes[] = {256, 1024, 1600, 2048, 4096, 8192, 16384};
  for (size_t s : probes) {
    void *p = malloc(s);
    out += "malloc(" + String((unsigned)s) + ")=" + String(p ? "ok" : "FAIL") + "\n";
    free(p);
  }
  web.send(200, "text/plain", out);
}

static void handleDebugSendTest() {
  size_t n = web.hasArg("n") ? web.arg("n").toInt() : 4000;
  size_t chunk = web.hasArg("chunk") ? web.arg("chunk").toInt() : n;
  if (n > 32768) n = 32768;
  if (chunk == 0 || chunk > n) chunk = n;
  web.setContentLength(n);
  web.send(200, "text/plain", "");
  static char buf[1024];
  memset(buf, 'x', sizeof(buf));
  size_t sent = 0;
  uint32_t t0 = millis();
  while (sent < n) {
    size_t want = min(chunk, n - sent);
    size_t done = 0;
    while (done < want) {
      size_t piece = min(want - done, sizeof(buf));
      size_t w = web.client().write((const uint8_t *)buf, piece);
      if (w == 0) break;
      done += w;
    }
    sent += done;
    if (done < want) break;
  }
  Serial.printf("[%lu] sendtest n=%u chunk=%u sent=%u in %lums\n", (unsigned long)millis(), (unsigned)n,
                (unsigned)chunk, (unsigned)sent, (unsigned long)(millis() - t0));
}

static void handleDebugTmLogin() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  tm = TmState();  // force a clean login, not "already logged in from last time"
  xSemaphoreGive(stateMutex);
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  tmMqtt.disconnect();
  xSemaphoreGive(tmMqttMutex);
  tmLastErr = "";
  bool loginOk = tmLogin();
  bool devOk = loginOk && tmFetchDevices();
  bool certInfoOk = devOk && tmFetchMqttClientInfo();
  bool mqttOk = certInfoOk && tmMqttConnect();
  // tmMqttConnect() already subscribed to the per-user topic; give the broker a moment
  // to deliver its own "user:device:list" push on that subscription before reporting
  // mqttReady (see tmPoll()'s !mqttReady branch for why this needs no REST nudge).
  for (int i = 0; i < 10 && mqttOk; i++) {
    xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
    tmMqtt.loop();
    xSemaphoreGive(tmMqttMutex);
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    bool ready = tm.mqttReady;
    xSemaphoreGive(stateMutex);
    if (ready) break;
    delay(300);
  }
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String deviceId = tm.deviceId, deviceModel = tm.deviceModel;
  String clientId = tm.mqttClientId, subTopic = tm.userSubTopic, pubTopic = tm.pubTopic;
  bool mqttReady = tm.mqttReady;
  String region = cfg.tmRegion, mode = cfg.tmMode;
  bool emailSet = cfg.tmEmail.length(), passSet = cfg.tmPassword.length();
  bool certSet = cfg.tmClientCert.length(), keySet = cfg.tmClientKey.length();
  xSemaphoreGive(stateMutex);
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  bool mqttConnected = tmMqtt.connected();
  xSemaphoreGive(tmMqttMutex);
  String out = "mode=" + mode + "\nregion=" + region + " (" + tmApiBase() + ")" +
               "\nemail_set=" + String(emailSet ? "yes" : "no") +
               "\npassword_set=" + String(passSet ? "yes" : "no") +
               "\ncert_set=" + String(certSet ? "yes" : "no") + "\nkey_set=" + String(keySet ? "yes" : "no") +
               "\nlogin_ok=" + String(loginOk ? "1" : "0") +
               "\ndevice_found=" + String(devOk ? "1" : "0") +
               "\ndevice_id=" + deviceId + "\ndevice_model=" + deviceModel +
               "\nmqtt_client_id=" + clientId + "\nmqtt_sub_topic=" + subTopic +
               "\nmqtt_connected=" + String(mqttConnected ? "1" : "0") +
               "\nmqtt_pub_topic=" + pubTopic + "\nmqtt_ready=" + String(mqttReady ? "1" : "0") +
               "\nfree_heap=" + String((unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT)) +
               "\nlast_error=" + tmLastErr;
  web.send(200, "text/plain", out);
}

// Investigative only: dumps the raw /app/mqtt/cert/apply response so its actual shape
// (field names, whether p12Url is directly fetchable, etc.) can be inspected before the
// MQTT/mTLS client gets built against it.
static void handleDebugTmCert() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool loggedIn = tm.loggedIn;
  xSemaphoreGive(stateMutex);
  tmLastErr = "";
  if (!loggedIn && !tmLogin()) { web.send(200, "text/plain", "login failed: " + tmLastErr); return; }
  String raw;
  bool ok = tmFetchMqttCertRaw(raw);
  web.send(200, "text/plain", ok ? raw : ("fetch failed: " + tmLastErr));
}

// For the settings page's "Get certificate automatically" button: logs in if needed,
// asks ThermoMaven for the account's MQTT certificate bundle and downloads it, and hands
// it to the browser as base64 with its password: {"ok":true,"p12":"...","password":"..."}.
// The browser does the unpacking (see handleRoot) since the bundle uses RC2-40, which
// this ESP32's mbedTLS can't decrypt.
static void handleTmCertP12() {
  auto fail = [](const String &why) {
    JsonDocument d;
    d["ok"] = false;
    d["error"] = why;
    String out;
    serializeJson(d, out);
    web.send(200, "application/json", out);
  };
  if (cfg.tmMode != "standalone") { fail("switch Data source to Standalone and save first"); return; }
  if (!cfg.tmEmail.length() || !cfg.tmPassword.length()) { fail("save your ThermoMaven email and password first"); return; }
  // An open MQTT session holds most of the TLS memory; drop it so this request's own TLS
  // handshakes have room (the poll task reconnects by itself afterwards).
  xSemaphoreTake(tmMqttMutex, portMAX_DELAY);
  tmMqtt.disconnect();
  tmTlsClient.stop();
  xSemaphoreGive(tmMqttMutex);

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool loggedIn = tm.loggedIn;
  xSemaphoreGive(stateMutex);
  tmLastErr = "";
  if (!loggedIn && !tmLogin()) { fail("ThermoMaven login failed: " + tmLastErr); return; }
  String raw;
  if (!tmFetchMqttCertRaw(raw)) { fail("certificate request failed: " + tmLastErr); return; }
  JsonDocument doc;
  if (deserializeJson(doc, raw) || String((const char *)(doc["code"] | "")) != "0") { fail("unexpected reply: " + raw.substring(0, 120)); return; }
  String url = doc["data"]["p12Url"] | "";
  String pw = doc["data"]["p12Password"] | "";
  if (!url.length() || !pw.length()) { fail("reply had no certificate link"); return; }

  HTTPClient http;
  if (!http.begin(url)) { fail("bad certificate link"); return; }
  http.setTimeout(10000);
  int code = http.GET();
  if (code != 200) { fail("certificate download: HTTP " + String(code)); http.end(); return; }
  int len = http.getSize();
  if (len <= 0 || len > 16384) { fail("unexpected certificate size " + String(len)); http.end(); return; }
  std::vector<uint8_t> buf(len);
  WiFiClient *s = http.getStreamPtr();
  int got = 0;
  uint32_t start = millis();
  while (got < len && millis() - start < 10000) {
    int n = s->read(buf.data() + got, len - got);
    if (n > 0) got += n; else delay(5);
  }
  http.end();
  if (got != len) { fail("certificate download cut short"); return; }

  size_t b64len = 0;
  mbedtls_base64_encode(nullptr, 0, &b64len, buf.data(), len);
  std::vector<unsigned char> b64(b64len + 1);
  mbedtls_base64_encode(b64.data(), b64.size(), &b64len, buf.data(), len);
  b64[b64len] = 0;
  String out = "{\"ok\":true,\"p12\":\"";
  out += (const char *)b64.data();
  out += "\",\"password\":\"" + pw + "\"}";
  web.send(200, "application/json", out);
}

// Investigative only: dumps the raw device-list response (probe colors, topics, etc.
// aren't captured by tmFetchDevices() yet -- need to see the real shape first).
static void handleDebugTmDevices() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool loggedIn = tm.loggedIn;
  xSemaphoreGive(stateMutex);
  tmLastErr = "";
  if (!loggedIn && !tmLogin()) { web.send(200, "text/plain", "login failed: " + tmLastErr); return; }
  HTTPClient http;
  if (!http.begin(tmApiBase() + "/app/device/share/my/device/list")) { web.send(200, "text/plain", "http.begin failed"); return; }
  tmAddAuthHeaders(http, "");
  http.setTimeout(8000);
  int code = http.POST((uint8_t *)nullptr, 0);
  String resp = code > 0 ? http.getString() : http.errorToString(code);
  http.end();
  web.send(200, "text/plain", "HTTP " + String(code) + ":\n" + resp);
}

// A friendly page around /screen.bmp: full-size, auto-refreshing, with a caption and a
// direct "save image" link -- meant for grabbing a quick shot of the cook to post or
// text to someone, rather than reading raw pixel data.
static void handleShare() {
#ifdef BOARD_FREENOVE4
  // This board's panel has no MISO/SDO line wired, so there's no pixel data to mirror.
  String html;
  html.reserve(512);
  html += htmlHead("ThermoMaven - share");
  html += "<h1>ThermoMaven</h1>";
  html += "<p class='muted'>Screen mirror isn't available on this board (its panel has no readback wire).</p>";
  html += "<p><a href='/'>Back</a></p>";
  html += "</main></body></html>";
  web.send(200, "text/html", html);
#else
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);
  String html;
  html.reserve(2048);
  html += htmlHead("ThermoMaven - share");
  html += "<h1>ThermoMaven</h1>";
  html += "<div class='card' style='padding:0;overflow:hidden'>"
          "<img id='shot' src='/screen.bmp' style='display:block;width:100%;image-rendering:pixelated' "
          "onload=\"document.getElementById('ts').textContent=new Date().toLocaleTimeString()\"></div>";
  html += "<p class='muted'>Last updated <span id='ts'>just now</span> &middot; "
          "Probe " + (isnan(snap.current) ? String("--") : String(snap.current, 0)) + "&deg;F, target " +
          (isnan(snap.target) ? String("--") : String(snap.target, 0)) + "&deg;F</p>";
  html += "<p><a href='/screen.bmp' download='thermomaven.bmp'>Save image</a> &middot; "
          "<a href=\"javascript:document.getElementById('shot').src='/screen.bmp?'+Date.now()\">Refresh</a> "
          "&middot; <a href='/'>Back</a></p>";
  html += "</main></body></html>";
  web.send(200, "text/html", html);
#endif
}

// Screen mirror: reads the ILI9341's own GRAM back over the TFT's MISO line (the
// standard CYD wires it up, so this needs no extra hardware) and streams it out as a
// 24-bit BMP. Lets a remote session see exactly what's on the physical screen right
// now without anyone standing in front of it.
static void handleScreenBmp() {
#ifdef BOARD_FREENOVE4
  // No MISO/SDO line on this board's panel -- readRect() would just return garbage/zeros,
  // so don't stream a bogus (solid black) BMP.
  web.send(404, "text/plain", "Screen mirror isn't available on this board (its panel has no readback wire).");
  return;
#endif
  const uint32_t rowBytes = (uint32_t)W * 3;  // 320*3 = 960, a multiple of 4: no BMP row padding needed
  const uint32_t pixelDataSize = rowBytes * H;
  const uint32_t fileSize = 54 + pixelDataSize;

  uint8_t header[54] = {0};
  header[0] = 'B'; header[1] = 'M';
  memcpy(&header[2], &fileSize, 4);
  uint32_t dataOffset = 54;
  memcpy(&header[10], &dataOffset, 4);
  uint32_t dibSize = 40;
  memcpy(&header[14], &dibSize, 4);
  int32_t w32 = W, hNeg = -H;  // negative height = rows stored top-down
  memcpy(&header[18], &w32, 4);
  memcpy(&header[22], &hNeg, 4);
  uint16_t planes = 1, bpp = 24;
  memcpy(&header[26], &planes, 2);
  memcpy(&header[28], &bpp, 2);
  memcpy(&header[34], &pixelDataSize, 4);

  web.setContentLength(fileSize);
  web.send(200, "image/bmp", "");
  web.sendContent((const char *)header, sizeof(header));

  uint16_t rowPix[W];
  uint8_t rowOut[W * 3];
  for (int y = 0; y < H; y++) {
    tft.readRect(0, y, W, 1, rowPix);
    for (int x = 0; x < W; x++) {
      uint16_t p = rowPix[x];
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
      // The ST7796's readback arrives one bit late: TFT_eSPI hands back each pixel's two
      // bytes (byte-swapped for pushRect) shifted right by one bit, with the next pixel's
      // top bit missing from its bottom. Undo both, or grey labels come out near-black,
      // green red and orange blue.
      auto unswap = [](uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); };
      uint16_t next = (x + 1 < W) ? unswap(rowPix[x + 1]) : 0;
      p = (uint16_t)((unswap(p) << 1) | (next >> 15));
#elif defined(BOARD_FREENOVE28)
      // Unlike cyd40/freenove4, this board's readback is a plain byte-swap with no extra
      // bit shift -- confirmed via /debug/rawpix (grey label 0x8410 reads back as exactly
      // byte-swapped 0x1084, green 0x07E0 as exactly 0xE007). Applying the one-bit-late
      // undo above corrupted dim colors (grey labels went near-black) while leaving bright
      // saturated colors looking almost right by coincidence (white is a fixed point of
      // that transform; green only lost its bottom bit).
      p = (uint16_t)((p >> 8) | (p << 8));
#else
      // The 2.8" ILI9341 readback is two bytes out of step in its R,G,B byte stream: each
      // value TFT_eSPI returns (byte-swapped) holds this pixel's blue in its red slot, and
      // the *next* pixel's red and green in its green and blue slots (a white run reads back
      // cyan, white..., red). So this pixel's red and green come from the previous value.
      auto unswap = [](uint16_t v) { return (uint16_t)((v >> 8) | (v << 8)); };
      uint16_t cur = unswap(p), prev = x > 0 ? unswap(rowPix[x - 1]) : 0;
      uint16_t r5 = ((prev >> 5) & 0x3F) >> 1, g6 = (prev & 0x1F) << 1, b5 = cur >> 11;
      p = (uint16_t)((r5 << 11) | (g6 << 5) | b5);
#endif
      uint8_t r = (p >> 11) & 0x1F, g = (p >> 5) & 0x3F, b = p & 0x1F;
      uint8_t r8 = (r * 255) / 31, g8 = (g * 255) / 63, b8 = (b * 255) / 31;
      // No inversion step here even with invertColors on: on the 2.8" board the readback
      // already matches what the panel shows (inverting it gave a white background).
      rowOut[x * 3 + 0] = b8;
      rowOut[x * 3 + 1] = g8;
      rowOut[x * 3 + 2] = r8;
    }
    web.sendContent((const char *)rowOut, rowBytes);
  }
}

static void handleFavicon() {
  web.send_P(200, "image/x-icon", (const char *)FAVICON_ICO, sizeof(FAVICON_ICO));
}

// Raw samples for the web graph (handleGraphPage below), same buffer the device's own
// graph screen reads. Built by hand rather than with ArduinoJson -- up to 480 points,
// three arrays -- to avoid sizing a JsonDocument for that.
static void handleHistory() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  float target = cook.target;
  xSemaphoreGive(stateMutex);
  String out;
  out.reserve(histCount * 24 + 64);
  out += "{\"interval\":60,\"nowSec\":" + String((uint32_t)time(nullptr)) +
         ",\"target\":" + (isnan(target) ? String("null") : String(target, 1));
  out += ",\"t\":[";
  for (int i = 0; i < histCount; i++) { if (i) out += ','; out += String(histAt(i).sec); }
  out += "],\"p\":[";
  for (int i = 0; i < histCount; i++) {
    if (i) out += ',';
    float v = histDec(histAt(i).probe);
    out += isnan(v) ? String("null") : String(v, 1);
  }
  out += "],\"g\":[";
  for (int i = 0; i < histCount; i++) {
    if (i) out += ',';
    float v = histDec(histAt(i).grill);
    out += isnan(v) ? String("null") : String(v, 1);
  }
  out += "]}";
  web.send(200, "application/json", out);
}

// The web page's own graph, drawn with a plain <canvas> (no CDN chart library -- this
// has to work with no internet access, same reasoning as the rest of this page) that
// re-fetches /history every 15s.
static void handleGraphPage() {
  String html;
  html.reserve(3072);
  html += htmlHead("ThermoMaven - graph");
  html += "<h1>Temperature history</h1>";
  html += "<div class='card' style='padding:10px 10px 4px'>"
          "<canvas id='c' width='600' height='320' style='width:100%;height:auto;display:block'></canvas>"
          "<div class='muted' style='margin:6px 0 2px;display:flex;gap:14px'>"
          "<span style='color:#f90'>&#9644; Probe</span><span style='color:#0cc'>&#9644; Grill</span>"
          "<span id='span'></span></div></div>";
  html += "<p><a href='/'>Back</a></p>";
  // Clock labels use the browser's own locale/timezone (toLocaleTimeString with no
  // timezone argument) straight from the real epoch seconds /history reports -- unlike
  // the device's own graph, which has no such thing and has to be told a UTC offset
  // (the settings page's "Time zone" field) to show the same clock times on its screen.
  html += R"JS(<script>
function fmtSpan(s){s=Math.round(s);var h=Math.floor(s/3600),m=Math.floor((s%3600)/60);return h?(h+'h '+m+'m'):(m+'m')}
function fmtClock(epochSec){return new Date(epochSec*1000).toLocaleTimeString([],{hour:'numeric',minute:'2-digit'})}
async function load(){
  var r=await fetch('/history'),d=await r.json();
  var cv=document.getElementById('c'),ctx=cv.getContext('2d'),W=cv.width,H=cv.height,pad={l:40,r:10,t:14,b:36};
  ctx.clearRect(0,0,W,H);
  var cs=getComputedStyle(document.documentElement);
  var muted=cs.getPropertyValue('--muted').trim()||'#888',line=cs.getPropertyValue('--line').trim()||'#333';
  var n=d.t.length;
  document.getElementById('span').textContent=n?('Last '+fmtSpan(d.nowSec-d.t[0])):'';
  if(n<2){ctx.fillStyle=muted;ctx.font='14px sans-serif';ctx.fillText('Not enough data yet',pad.l,H/2);return}
  var lo=Infinity,hi=-Infinity;
  d.p.concat(d.g).forEach(function(v){if(v!=null){lo=Math.min(lo,v);hi=Math.max(hi,v)}});
  if(d.target!=null){lo=Math.min(lo,d.target);hi=Math.max(hi,d.target)}
  if(hi-lo<10){var m=(hi+lo)/2;lo=m-5;hi=m+5}
  var pd=(hi-lo)*0.08;lo-=pd;hi+=pd;
  var t0=d.t[0],span=Math.max(1,d.t[n-1]-t0);
  var plotW=W-pad.l-pad.r,plotH=H-pad.t-pad.b;
  function px(t){return pad.l+(t-t0)/span*plotW}
  function py(v){return pad.t+plotH*(1-(v-lo)/(hi-lo))}
  ctx.strokeStyle=muted;ctx.strokeRect(pad.l,pad.t,plotW,plotH);
  ctx.font='11px sans-serif';
  ctx.strokeStyle=line;ctx.fillStyle=muted;ctx.textAlign='right';ctx.textBaseline='middle';
  for(var i=0;i<=2;i++){
    var v=hi-(hi-lo)*i/2,gy=py(v);
    if(i>0&&i<2){ctx.beginPath();ctx.moveTo(pad.l,gy);ctx.lineTo(pad.l+plotW,gy);ctx.stroke()}
    ctx.fillText(Math.round(v)+'°',pad.l-6,gy)
  }
  ctx.textBaseline='top';
  for(var i=0;i<=2;i++){
    var t=t0+span*i/2,gx=px(t);
    if(i>0&&i<2){ctx.beginPath();ctx.moveTo(gx,pad.t);ctx.lineTo(gx,pad.t+plotH);ctx.stroke()}
    ctx.textAlign=i==0?'left':(i==2?'right':'center');
    ctx.fillText(fmtClock(t),gx,pad.t+plotH+6)
  }
  if(d.target!=null){
    var ty=py(d.target);ctx.setLineDash([4,4]);ctx.strokeStyle=muted;ctx.beginPath();
    ctx.moveTo(pad.l,ty);ctx.lineTo(pad.l+plotW,ty);ctx.stroke();ctx.setLineDash([])
  }
  function series(vals,color){
    ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();var started=false;
    for(var i=0;i<n;i++){var v=vals[i];if(v==null){started=false;continue}
      var x=px(d.t[i]),y=py(v);if(!started){ctx.moveTo(x,y);started=true}else ctx.lineTo(x,y)}
    ctx.stroke()
  }
  series(d.p,'#f90');series(d.g,'#0cc')
}
load();setInterval(load,15000);
</script>)JS";
  html += "</main></body></html>";
  web.send(200, "text/html", html);
}

static void startServices() {
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  web.on("/", handleRoot);
  web.on("/theme", HTTP_POST, handleTheme);
  web.on("/tmcert/p12", HTTP_GET, handleTmCertP12);
  web.on("/settings", HTTP_POST, handleSettingsPost);
  web.on("/recalibrate", HTTP_POST, handleRecalibrate);
  web.on("/debug/settemp", HTTP_POST, handleDebugSetTemp);
  web.on("/debug/tmlogin", HTTP_GET, handleDebugTmLogin);
  web.on("/debug/tmstatus", HTTP_GET, handleDebugTmStatus);
  web.on("/debug/mem", HTTP_GET, handleDebugMem);
  web.on("/debug/rawpix", HTTP_GET, handleDebugRawPix);
  web.on("/debug/sendtest", HTTP_GET, handleDebugSendTest);
  web.on("/debug/tmcert", HTTP_GET, handleDebugTmCert);
  web.on("/debug/tmdevices", HTTP_GET, handleDebugTmDevices);
  web.on("/screen.bmp", HTTP_GET, handleScreenBmp);
  web.on("/share", HTTP_GET, handleShare);
  web.on("/favicon.ico", HTTP_GET, handleFavicon);
  web.on("/history", HTTP_GET, handleHistory);
  web.on("/graph", HTTP_GET, handleGraphPage);
  ElegantOTA.begin(&web);
  ElegantOTA.onStart([]() { showMessage("Updating firmware", "Receiving over WiFi...", "Don't unplug the board."); });
  ElegantOTA.onEnd([](bool ok) {
    if (ok) showMessage("Update done", "Restarting...", "", C_GOOD);
    else { showMessage("Update failed", "The old firmware is still installed.", "", C_BAD); delay(2000); drawCookScreen(); }
  });
  web.begin();
  servicesUp = true;
  Serial.println("Web page at http://" HOSTNAME ".local");
}

// ------------------------------------------------------------------ setup / loop
// Logs every failed heap allocation (size, requesting function, current poll stage). ROM
// printf, not Serial: this runs inside the failing allocation and mustn't allocate itself.
static void onAllocFailed(size_t size, uint32_t caps, const char *fn) {
  esp_rom_printf("[%u] ALLOC FAILED %u bytes caps=0x%x in %s, stage=%s, free8=%u\n", (unsigned)millis(),
                 (unsigned)size, (unsigned)caps, fn ? fn : "?", tmStage,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
}

void setup() {
  Serial.begin(115200);
  heap_caps_register_failed_alloc_callback(onAllocFailed);
  // Snapshot whatever tmStage says *before* anything in this boot can overwrite it --
  // on a true cold power-on this RTC-retained memory is uninitialized garbage, which
  // esp_reset_reason() tells apart from an actual prior crash. Treating brownout as a
  // crash too: WiFi/TLS current spikes are a known trigger on marginal 5V supplies
  // (common on these cheap CYD boards), and it was showing up as an unexplained reboot
  // that this check wasn't catching.
  esp_reset_reason_t resetReason = esp_reset_reason();
  tmLastResetReason = (int)resetReason;
  bool wasCrash = resetReason == ESP_RST_PANIC || resetReason == ESP_RST_TASK_WDT ||
                  resetReason == ESP_RST_INT_WDT || resetReason == ESP_RST_WDT ||
                  resetReason == ESP_RST_BROWNOUT;
  if (wasCrash) {
    strlcpy(tmStageAtBoot, tmStage, sizeof(tmStageAtBoot));
  } else {
    strlcpy(tmStageAtBoot, "(not a crash)", sizeof(tmStageAtBoot));
  }
  tmSetStage("boot");
  stateMutex = xSemaphoreCreateMutex();
  tmMqttMutex = xSemaphoreCreateMutex();
  // The cloud derives the MQTT client id from this (android-<userId>-US-<deviceSn>), and
  // AWS takes ~20s to authorize a brand-new client id -- with a fresh random one every
  // boot, every connect attempt in that window timed out waiting for CONNACK. Keeping it
  // fixed across reboots (like the phone app does) reuses an id AWS already knows.
  prefs.begin("thermomaven", false);
  tmDeviceSn = prefs.getString("tmSn", "");
  if (tmDeviceSn.length() != 16) {
    tmDeviceSn = "";
    for (int i = 0; i < 16; i++) tmDeviceSn += "0123456789abcdef"[esp_random() % 16];
    prefs.putString("tmSn", tmDeviceSn);
  }
  prefs.end();
  tft.init();
  settingsLoad();
  applyTimezone();
  applyRotation();
  applyInversion();
#if defined(BOARD_CYD40) || defined(BOARD_FREENOVE4)
  // W/H are 480x320 here (this board's full native panel size, see the #define above),
  // so the UI and touch calibration below draw to and calibrate against the whole screen
  // -- no viewport/letterboxing needed.
  tft.fillScreen(TFT_BLACK);
#endif

  xptBegin();
  loadTouchAff();

  RawTouch p;
  bool held = rawTouched(p);
  showMessage("ThermoMaven", "v" FW_VERSION, held ? "Recalibrating..." : "Hold the screen now to recalibrate");
  delay(600);
  if (!haveAff || held) calibrateTouch();

  lv_init();
  lv_disp_draw_buf_init(&lvDrawBuf, lvPixels, nullptr, sizeof(lvPixels) / sizeof(lvPixels[0]));
  static lv_disp_drv_t dispDrv;
  lv_disp_drv_init(&dispDrv);
  dispDrv.hor_res = W;
  dispDrv.ver_res = H;
  dispDrv.flush_cb = lvFlush;
  dispDrv.draw_buf = &lvDrawBuf;
  lv_disp_drv_register(&dispDrv);
  lv_indev_drv_init(&indevDrv);
  indevDrv.type = LV_INDEV_TYPE_POINTER;
  indevDrv.read_cb = lvTouch;
  lv_indev_drv_register(&indevDrv);
#ifdef BOARD_CYD40
  // LVGL's own periodic timers (indev read and display refresh alike) don't fire
  // reliably on this board for reasons never root-caused -- loop() below drives
  // both of their public callbacks (lv_indev_read_timer_cb / lv_refr_now) directly
  // instead of relying on lv_timer_handler()'s own scheduling for them.
#endif
  lv_obj_set_style_bg_color(lv_scr_act(), lv_color_black(), 0);

  showMessage("ThermoMaven", "Connecting to WiFi...");
  TouchWifiProvisioner::setOnDisconnected([]() {
    wifiUp = false;
    if (!pickerOpen) drawCookScreen();
  });
  TouchWifiProvisioner::begin(lv_scr_act(), HOSTNAME, [](const String &ip) {
    wifiUp = true;
    pickerOpen = false;
    // Modem power-save duty-cycles the radio between beacons when nothing's actively
    // transmitting. Standalone mode's MQTT connection needs to receive unsolicited
    // broker pushes at any time, which power-save's sleep window can delay or drop.
    // Costs a little extra idle current; worth it here.
    WiFi.setSleep(false);
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");  // standalone mode's request signing needs real wall-clock time
    if (!servicesUp) startServices();
    static bool pollTaskStarted = false;
    if (!pollTaskStarted) {
      pollTaskStarted = true;
      // Measured peak stack use is ~5KB (poll_stack_unused_min in /debug/tmstatus, through
      // logins and MQTT handshakes) -- mbedTLS keeps its big buffers on the heap, not the
      // stack. It used to be 32KB, which with the TLS pool left ~7KB of usable RAM for
      // WiFi/lwIP and the board kept dropping off the network.
      xTaskCreatePinnedToCore(haPollTask, "haPoll", 14336, nullptr, 1, &haPollTaskHandle, 0);
      // Only standalone mode does TLS; HA mode keeps the RAM. An open MQTT session holds
      // ~43KB of this pool; a handshake's brief peak (~58KB) spills into the general heap
      // via tmTlsCalloc()'s fallback.
      if (cfg.tmMode == "standalone") tmTlsPoolInit(52 * 1024);
      // The *remaining* crashes (confirmed via esp_reset_reason() == ESP_RST_TASK_WDT,
      // exposed at /debug/tmstatus) were a second, different problem: this task's
      // blocking TLS/HTTPS calls don't yield often enough internally, so they can
      // starve core 0's idle task long enough to trip ITS watchdog -- a well-known
      // ESP32 gotcha with a background task doing blocking network I/O pinned to one
      // core. Core 1 (touch/display/web server) keeps its watchdog; only the core this
      // background task owns has it disabled.
      disableCore0WDT();
    }
    drawCookScreen();
  });
  lv_obj_invalidate(lv_scr_act());
  lv_timer_handler();
}

void loop() {
  // Both boards: LVGL's own indev timer doesn't fire here (on the 2.8" too -- without this
  // the WiFi setup screens ignored every tap while touch calibration, which reads touch
  // directly, worked fine), so poll it from here.
  // loop() has no delay() anywhere, so without this gate the touch-SPI read inside
  // lv_indev_read_timer_cb() below would run as fast as the CPU allows -- hundreds/
  // thousands of times a second instead of LVGL's intended ~30ms indev poll period.
  // That nonstop SPI traffic was starving the WiFi scan (confirmed: scan never
  // completed, UI stuck on "Scanning for networks..."). Match the library's own
  // LV_INDEV_DEF_READ_PERIOD (30ms) instead of hammering the bus.
  static unsigned long lastTouchPoll = 0;
  if (millis() - lastTouchPoll >= 30) {
    lastTouchPoll = millis();
    if (indevDrv.read_timer) lv_indev_read_timer_cb(indevDrv.read_timer);
  }
  TouchWifiProvisioner::loop();
  {
    // Serial heartbeat from this core, independent of the network: shows whether the
    // board is alive and what WiFi/heap/poll-task state it's in even while it can't be
    // reached over the network at all.
    static uint32_t lastBeat = 0;
    if (millis() - lastBeat >= 2000) {
      lastBeat = millis();
      Serial.printf("[%lu] hb wifi=%d rssi=%d up=%d heap=%u min=%u tls=%u fb=%lu stage=%s msgs=%lu\n",
                    (unsigned long)millis(), (int)WiFi.status(), (int)WiFi.RSSI(), (int)wifiUp,
                    (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                    (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT), (unsigned)tmTlsPoolFree(),
                    (unsigned long)tmTlsFallbackAllocs, tmStage, (unsigned long)tmMsgCount);
    }
  }
  if (!wifiUp) {
    // The child-count-diff this replaced only caught lv_scr_act()'s own direct
    // children changing (e.g. a brand-new provisioner screen appearing -- that's
    // why language->picker and similar whole-screen transitions always redrew
    // fine). TouchWifiProvisioner rebuilds its network list as a *grandchild*
    // (inside _screen/_list) once a scan completes, which never changes
    // lv_scr_act()'s own child count -- so that redraw was never queued.
    // But the deeper issue is that LVGL's own periodic display-refresh timer isn't
    // firing on this board at all -- the same underlying problem as the indev read
    // timer above, just not noticed until a screen needed a *second* redraw.
    // lv_refr_now(NULL) calls the display's internal refresh callback directly, the
    // same way indevDrv's is driven manually above, bypassing whatever is wrong
    // with LVGL's own timer scheduling here.
    static unsigned long lastRefresh = 0;
    if (millis() - lastRefresh >= 30) {
      lastRefresh = millis();
      lv_obj_invalidate(lv_scr_act());
      lv_refr_now(NULL);
    }
  }
  if (!wifiUp || pickerOpen) lv_timer_handler();
  if (servicesUp) { web.handleClient(); ElegantOTA.loop(); }

  if (!wifiUp || pickerOpen) {
    // CYD-PhotoFrame's equivalent loop (lv_timer_handler(); TouchWifiProvisioner::loop();)
    // paces every pass with delay(5) and has no touch/scan issues; ours had no delay
    // anywhere, so it busy-spun the CPU/SPI/display bus as fast as possible between
    // touch reads even after throttling those reads themselves. Match their cadence.
    delay(5);
    return;
  }

  // One sample a minute into the history buffer the graph reads, on both the device
  // screen and the web page. If the graph is open, redraw it now so a new point
  // actually shows up without the user having to back out and tap back in.
  static uint32_t lastHistSample = 0;
  if (millis() - lastHistSample >= 60000) {
    lastHistSample = millis();
    histSample();
    if (graphOpen) drawGraphScreen();
  }

  // HA polling runs on its own core (haPollTask); here we just redraw when it has
  // actually written something new, plus a periodic forced redraw so the WiFi/HA dot's
  // "stale" state still updates. A full tft.fillScreen() every iteration would just
  // flicker the screen for no reason.
  static uint32_t lastDraw = 0;
  static CookStatus lastDrawn;
  static bool haveLastDrawn = false;
  if (!keypadOpen && !graphOpen && millis() - lastDraw > 300) {
    lastDraw = millis();
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    CookStatus snap = cook;
    xSemaphoreGive(stateMutex);
    // NaN != NaN is always true, so a plain != on a value that's NaN every time (e.g. an
    // HA sensor stuck at "unknown") would call that "changed" on every single check and
    // redraw/flicker forever -- treat "both NaN" as "unchanged".
    auto floatChanged = [](float a, float b) { return (isnan(a) || isnan(b)) ? (isnan(a) != isnan(b)) : a != b; };
    bool changed = !haveLastDrawn || floatChanged(snap.current, lastDrawn.current) ||
                   floatChanged(snap.target, lastDrawn.target) || floatChanged(snap.grill, lastDrawn.grill) ||
                   floatChanged(snap.remainingSec, lastDrawn.remainingSec) ||
                   floatChanged(snap.probeBattery, lastDrawn.probeBattery) ||
                   floatChanged(snap.baseBattery, lastDrawn.baseBattery) ||
                   snap.baseBatteryStatus != lastDrawn.baseBatteryStatus ||
                   snap.cookState != lastDrawn.cookState || snap.haOk != lastDrawn.haOk;
    static uint32_t lastForced = 0;
    bool themeForced = screenThemeChanged;
    bool forced = millis() - lastForced > 4000 || themeForced;
    screenThemeChanged = false;
    // While still unconfigured, drawCookScreen() redirects to drawSetupScreen() instead of
    // drawing the cook chrome -- so updateCookValues() (which assumes the chrome is already
    // on screen) would paint cook values over the setup screen instead.
    static bool lastNeedsSetup = true;
    bool nowNeedsSetup = needsSetup();
    bool setupStateChanged = nowNeedsSetup != lastNeedsSetup;
    lastNeedsSetup = nowNeedsSetup;
    if (nowNeedsSetup) {
      // The setup screen's own content (hostname/IP, what's missing) doesn't depend on
      // cook data at all, so an ordinary "changed" from poll data drifting while
      // unconfigured (e.g. haOk toggling) is not a reason to redraw it -- that drove
      // drawSetupScreen()'s tft.fillScreen() on every poll tick, which is what was
      // blinking the screen. Only a first draw, a theme change, or actually entering
      // this state is worth repainting for.
      if (!haveLastDrawn || themeForced || setupStateChanged) {
        drawCookScreen();
        lastDrawn = snap;
        haveLastDrawn = true;
        lastForced = millis();
      }
    } else if (changed || forced) {
      // Only a first draw, a theme change, or just finishing setup needs the static
      // chrome redrawn too (fonts/colors change for the whole screen, or the chrome was
      // never actually drawn while the setup screen was up) -- everything else is just
      // one or more fields changing, handled by updateCookValues() with no
      // tft.fillScreen() anywhere in it (see its own comment for why that matters here).
      if (!haveLastDrawn || themeForced || setupStateChanged) drawCookScreen();
      else updateCookValues(snap);
      lastDrawn = snap;
      haveLastDrawn = true;
      lastForced = millis();
    } else if (cfg.tmMode == "standalone" && !needsSetup()) {
      drawTmStatusLine(false);  // only repaints its own strip, and only when the text changed
    }
  }
  // Over target: blink the probe number, on/off every half second. Only the number's own
  // strip is repainted, and only when the phase flips.
  static uint32_t lastBlinkCheck = 0;
  if (!keypadOpen && !graphOpen && millis() - lastBlinkCheck >= 50) {
    lastBlinkCheck = millis();
    static CookStatus snap;  // only the two temperatures are filled in or needed here
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    snap.current = cook.current;
    snap.target = cook.target;
    snap.probeBattery = cook.probeBattery;
    snap.baseBattery = cook.baseBattery;
    xSemaphoreGive(stateMutex);
    bool blink;
    probeColor(snap, blink);
    bool halfSec = (millis() / 500) % 2 == 0;
    bool phase = blink ? halfSec : true;
    if (phase != probeBlinkOn) {
      probeBlinkOn = phase;
      drawProbeTemp(snap);
    }
    // Battery at 20% or below: blink its percentage red, same rhythm.
    bool battBlink = cfg.tmMode == "standalone" && !needsSetup() &&
                     (battLow(snap.probeBattery) || battLow(snap.baseBattery));
    bool bphase = battBlink ? halfSec : true;
    if (bphase != battBlinkOn) {
      battBlinkOn = bphase;
      drawBattValues(snap);
    }
  }

  int x, y;
  if (getTap(x, y)) {
    if (keypadOpen) handleKeypadTap(x, y);
    else if (graphOpen) handleGraphTap(x, y);
    else handleCookTap(x, y);
  }
}
