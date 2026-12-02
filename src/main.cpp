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
#include <TFT_eSPI.h>
#include <lvgl.h>
#include <TouchWifiProvisioner.h>

#define FW_VERSION "1.12"
#define HOSTNAME "thermomaven"
static const int W = 320, H = 240;

#define C_BG 0x0000
#define C_PANEL 0x2104
#define C_TEXT 0xFFFF
#define C_LABEL 0x8410
#define C_ACCENT 0xFD20  // orange
#define C_GOOD 0x07E0    // green
#define C_WARN 0xFFE0    // yellow
#define C_BAD 0xF800     // red

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

// ------------------------------------------------------------------ settings (NVS)
struct Settings {
  bool flipped = false;        // screen turned 180 degrees
  bool invertColors = true;
  String haUrl = "http://homeassistant.local:8123";
  String haToken = "";
  String climateEntity = "climate.kitchen_thermomaven_g1_rmna_probe_1_control";
  String cookStateEntity = "sensor.kitchen_thermomaven_g1_rmna_cooking_state";
  String grillEntity = "sensor.kitchen_thermomaven_g1_rmna_probe_1_ambient_temperature";
  String remainingEntity = "sensor.kitchen_thermomaven_g1_rmna_remaining_cook_time";

  // Standalone mode: talk to the ThermoMaven cloud account directly, no Home Assistant
  // needed. "ha" (default) keeps today's behaviour untouched; "standalone" is new and
  // still a work in progress (see the standalone section below).
  String tmMode = "ha";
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

// ------------------------------------------------------------------ touch (bit-banged
// XPT2046, same driver and 5-point affine calibration as CYD-OBD2 / CYD-PhotoFrame)
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33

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

// Loads the affine calibration saved under our own namespace, or -- the first time
// this firmware runs on a board that was running CYD-OBD2 -- imports its calibration
// so the board does not need to be recalibrated just because the firmware changed.
static void loadTouchAff() {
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
  String cookState = "unknown";
  uint32_t lastOkMs = 0;
};
CookStatus cook;

// Guards cfg (read by the poll task, written by the web settings handler) and cook
// (written by the poll task, read by the display). HA polling happens on its own
// FreeRTOS task on the other core so a slow/blocked HTTP request never freezes touch
// handling on the main loop -- a tap landing mid-request used to just be dropped.
static SemaphoreHandle_t stateMutex;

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

// Runs on the other core so a slow or hung HA/cloud request never blocks touch/display.
static void haPollTask(void *) {
  for (;;) {
    if (cfg.tmMode == "standalone") tmPoll();
    else haPoll();
    vTaskDelay(pdMS_TO_TICKS(4000));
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
// Login and device discovery go over plain REST and are implemented below. Live probe
// readings and remote target-temperature control only arrive over ThermoMaven's AWS IoT
// MQTT broker, authenticated with a per-device client certificate that the REST API
// hands out as a PKCS#12 bundle (fetched, then converted to a PEM cert+key). That
// MQTT/mTLS layer is NOT implemented yet -- it's a separate, much larger piece of work
// (mbedTLS PKCS#12 parsing + a TLS-mutual-auth MQTT client), and this file's author
// can't test any of it without a real ThermoMaven account logged in. Until it lands,
// standalone mode will log in and find the device, but current/target/cook-state stay
// blank (same "--" the screen already shows while HA is unreachable).
#define TM_APP_KEY "bcd4596f1bb8419a92669c8017bf25e8"
#define TM_APP_ID "ap4060eff28137181bd"
#define TM_API_US "https://api.iot.thermomaven.com"
#define TM_API_EU "https://api.iot.thermomaven.de"

struct TmState {
  bool loggedIn = false;
  bool haveDevice = false;
  String token, userId, deviceId, deviceModel;
};
static TmState tm;
static String tmDeviceSn;  // random per-boot, mirrors the HA integration's device_sn
static String tmLastErr;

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
// one-off investigative tool, not yet wired into regular polling. Each call to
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

// Logs in and finds the device if needed; once both are done, live data needs the
// MQTT layer described above, so current/target/cook-state are left as-is (NaN/"--")
// rather than faked -- only the connectivity dot reflects standalone's own state here.
static void tmPoll() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool loggedIn = tm.loggedIn, haveDevice = tm.haveDevice;
  xSemaphoreGive(stateMutex);
  bool ok;
  if (!loggedIn) {
    ok = tmLogin();
  } else if (!haveDevice) {
    ok = tmFetchDevices();
  } else {
    ok = true;  // logged in, device known -- just no live data yet (see note above)
  }
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  cook.haOk = ok;
  if (ok) cook.lastOkMs = millis();
  xSemaphoreGive(stateMutex);
}

static bool tmSetTarget(float newTemp) {
  (void)newTemp;
  lastSetCode = 0;
  lastSetResp = "Standalone target control needs the MQTT layer (not built yet) -- switch "
                "to Home Assistant mode to set the target for now.";
  return false;
}

// ------------------------------------------------------------------ cook screen + keypad
static const Btn targetBox = {90, 112, 140, 44};
static bool keypadOpen = false;
static String keypadEntry;
static Btn kpKeys[12];
static const char *kpLabels[12] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "<-", "0", "OK"};
static Btn kpCancel = {W - 44, 4, 36, 30};

static void layoutKeypad() {
  int cols = 3, rows = 4, gap = 6;
  int gw = (W - gap * (cols + 1)) / cols;
  int top = 70;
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

static void drawCookScreen() {
  // Snapshot the shared cook status under the mutex, then draw from the copy --
  // the poll task updates these fields from the other core.
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);

  tft.fillScreen(C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(HOSTNAME ".local", 6, 4, 2);
  tft.setTextDatum(TR_DATUM);
  tft.drawString("v" FW_VERSION, W - 16, 4, 2);
  uint16_t dot = (millis() - snap.lastOkMs < 15000) ? C_GOOD : C_BAD;
  tft.fillCircle(W - 8, 10, 4, dot);

  int colL = W / 4, colR = (3 * W) / 4;
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("CURRENT", colL, 24, 2);
  tft.drawString("GRILL", colR, 24, 2);
  tft.setTextColor(C_TEXT, C_BG);
  String curStr = isnan(snap.current) ? "--" : String((int)roundf(snap.current));
  String grillStr = isnan(snap.grill) ? "--" : String((int)roundf(snap.grill));
  tft.drawString(curStr, colL, 64, 7);   // font 7 is 48px tall -- keep clear of the label below
  tft.drawString(grillStr, colR, 64, 7);

  // Bold white-on-black (vs. a pastel fill/text pair) so the target stays readable
  // whether or not invert-colours is on -- a full invert just swaps black and white.
  drawButtonEx(targetBox, (isnan(snap.target) ? "--" : String((int)roundf(snap.target)) + "F").c_str(), C_ACCENT, C_BG, C_TEXT, 2);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("TARGET (tap)", targetBox.x + targetBox.w / 2, targetBox.y - 10, 1);

  uint16_t bannerColor = C_LABEL;
  String banner = cookStateLabel(snap.cookState, bannerColor);
  tft.setTextColor(bannerColor, C_BG);
  tft.drawString(banner, W / 2, 184, 2);

  String eta = remainingLabel(snap.remainingSec);
  if (eta.length()) {
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(eta, W / 2, 204, 2);
  }

  if (!snap.haOk && millis() - snap.lastOkMs > 15000) {
    tft.setTextColor(C_BAD, C_BG);
    tft.drawString("Home Assistant unreachable", W / 2, 224, 1);
  }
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
  if (hit(targetBox, x, y)) openKeypad();
}

// ------------------------------------------------------------------ WiFi + LVGL glue
static lv_disp_draw_buf_t lvDrawBuf;
static lv_color_t lvPixels[320 * 10];
static bool wifiUp = false;
static bool pickerOpen = false;
static bool servicesUp = false;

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
  html += "<!doctype html><html><head><meta charset='utf-8'>"
          "<meta name='viewport' content='width=device-width,initial-scale=1'>"
          "<title>" + title + "</title><style>"
          "body{font:16px/1.5 system-ui,sans-serif;background:#11151c;color:#e6e9ef;margin:0;padding:16px}"
          "main{max-width:480px;margin:0 auto}"
          "h1{font-size:20px}label{display:block;margin-top:14px;color:#9aa3b2;font-size:13px}"
          "input[type=text],input[type=password]{width:100%;box-sizing:border-box;padding:8px;margin-top:4px;"
          "border:1px solid #2c3440;border-radius:6px;background:#1a2029;color:#e6e9ef}"
          "button,input[type=submit]{margin-top:16px;padding:10px 16px;border:0;border-radius:6px;"
          "background:#2aa8ec;color:#06202d;font-weight:600;cursor:pointer}"
          ".row{display:flex;align-items:center;gap:8px;margin-top:10px}"
          ".card{background:#1a2029;border:1px solid #2c3440;border-radius:8px;padding:14px;margin-top:16px}"
          "a{color:#2aa8ec}</style></head><body><main>";
  return html;
}

static void handleRoot() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  CookStatus snap = cook;
  xSemaphoreGive(stateMutex);
  String haState = snap.haOk ? "OK" : "not reachable";
  String html;
  html.reserve(4096);
  html += htmlHead("ThermoMaven Display");
  html += "<h1>ThermoMaven Display</h1>";
  html += "<div class='card'>WiFi: " + htmlEscape(WiFi.SSID()) + " (" + WiFi.localIP().toString() + ")<br>";
  html += "Home Assistant: " + haState + "<br>";
  html += "Current / target: " + (isnan(snap.current) ? String("--") : String(snap.current, 1)) + " / " +
          (isnan(snap.target) ? String("--") : String(snap.target, 1)) + " &deg;F<br>";
  html += "Grill temp: " + (isnan(snap.grill) ? String("--") : String(snap.grill, 1)) + " &deg;F<br>";
  html += "Cooking state: " + htmlEscape(snap.cookState) + "<br>";
  String eta = remainingLabel(snap.remainingSec);
  html += (eta.length() ? htmlEscape(eta) : String("Est. done: --")) + "<br>";
  html += "Firmware v" FW_VERSION "</div>";

  html += "<form method='POST' action='/settings'>";
  html += "<label>Data source</label><select name='mode'>"
          "<option value='ha'" + String(cfg.tmMode == "ha" ? " selected" : "") + ">Home Assistant</option>"
          "<option value='standalone'" + String(cfg.tmMode == "standalone" ? " selected" : "") +
          ">Standalone (ThermoMaven cloud, work in progress)</option></select>";
  html += "<label>Home Assistant base URL</label><input type='text' name='haUrl' value='" + htmlEscape(cfg.haUrl) + "'>";
  html += "<label>Long-lived access token (leave blank to keep the current one)</label>"
          "<input type='password' name='haTok' placeholder='" + String(cfg.haToken.length() ? "(unchanged)" : "paste a token") + "'>";
  html += "<label>Climate entity id</label><input type='text' name='climEnt' value='" + htmlEscape(cfg.climateEntity) + "'>";
  html += "<label>Cooking-state sensor entity id (optional)</label><input type='text' name='cookEnt' value='" + htmlEscape(cfg.cookStateEntity) + "'>";
  html += "<label>Grill temp sensor entity id (optional)</label><input type='text' name='grillEnt' value='" + htmlEscape(cfg.grillEntity) + "'>";
  html += "<label>Remaining cook time sensor entity id, in seconds (optional)</label><input type='text' name='remEnt' value='" + htmlEscape(cfg.remainingEntity) + "'>";
  html += "<label>ThermoMaven account email (standalone mode, work in progress)</label>"
          "<input type='text' name='tmEmail' value='" + htmlEscape(cfg.tmEmail) + "'>";
  html += "<label>ThermoMaven account password (leave blank to keep the current one)</label>"
          "<input type='password' name='tmPass' placeholder='" + String(cfg.tmPassword.length() ? "(unchanged)" : "") + "'>";
  html += "<label>ThermoMaven account region (e.g. US, UK, DE)</label><input type='text' name='tmRegion' value='" + htmlEscape(cfg.tmRegion) + "'>";
  html += "<label>MQTT client certificate, PEM (one-time setup, see README) -- leave blank to keep the current one"
          " (" + String(cfg.tmClientCert.length() ? "saved" : "not set") + ")</label>"
          "<textarea name='tmCert' rows='6' style='width:100%;box-sizing:border-box;margin-top:4px;"
          "font-family:monospace;font-size:12px;border:1px solid #2c3440;border-radius:6px;"
          "background:#1a2029;color:#e6e9ef' placeholder='-----BEGIN CERTIFICATE-----'></textarea>";
  html += "<label>MQTT client private key, PEM -- leave blank to keep the current one"
          " (" + String(cfg.tmClientKey.length() ? "saved" : "not set") + ")</label>"
          "<textarea name='tmKey' rows='6' style='width:100%;box-sizing:border-box;margin-top:4px;"
          "font-family:monospace;font-size:12px;border:1px solid #2c3440;border-radius:6px;"
          "background:#1a2029;color:#e6e9ef' placeholder='-----BEGIN PRIVATE KEY-----'></textarea>";
  html += "<div class='row'><input type='checkbox' name='flip' id='flip'" + String(cfg.flipped ? " checked" : "") + "><label for='flip' style='margin:0'>Rotate screen 180&deg;</label></div>";
  html += "<div class='row'><input type='checkbox' name='inv' id='inv'" + String(cfg.invertColors ? " checked" : "") + "><label for='inv' style='margin:0'>Invert colours</label></div>";
  html += "<input type='submit' value='Save'></form>";

  html += "<form method='POST' action='/recalibrate' onsubmit=\"return confirm('Restart and recalibrate the touch screen now?')\">"
          "<button type='submit'>Recalibrate touch</button></form>";
  html += "<p><a href='/update'>Firmware update (OTA)</a> &middot; <a href='/share'>Share screen (social media)</a> "
          "&middot; <a href='/screen.bmp'>Raw screen mirror</a></p>";
  html += "<p><a href='/debug/tmlogin'>Test ThermoMaven cloud login</a> (standalone mode)</p>";
  html += "</main></body></html>";
  web.send(200, "text/html", html);
}

static void handleSettingsPost() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  if (web.hasArg("haUrl")) cfg.haUrl = web.arg("haUrl");
  if (web.hasArg("haTok") && web.arg("haTok").length()) cfg.haToken = web.arg("haTok");
  if (web.hasArg("climEnt")) cfg.climateEntity = web.arg("climEnt");
  if (web.hasArg("cookEnt")) cfg.cookStateEntity = web.arg("cookEnt");
  if (web.hasArg("grillEnt")) cfg.grillEntity = web.arg("grillEnt");
  if (web.hasArg("remEnt")) cfg.remainingEntity = web.arg("remEnt");
  if (web.hasArg("mode")) {
    String newMode = web.arg("mode");
    if (newMode != cfg.tmMode) tm = TmState();  // mode switch -- force a fresh login next poll
    cfg.tmMode = newMode;
  }
  if (web.hasArg("tmEmail")) cfg.tmEmail = web.arg("tmEmail");
  if (web.hasArg("tmPass") && web.arg("tmPass").length()) cfg.tmPassword = web.arg("tmPass");
  if (web.hasArg("tmRegion")) cfg.tmRegion = web.arg("tmRegion");
  if (web.hasArg("tmCert") && web.arg("tmCert").length()) cfg.tmClientCert = web.arg("tmCert");
  if (web.hasArg("tmKey") && web.arg("tmKey").length()) cfg.tmClientKey = web.arg("tmKey");
  cfg.flipped = web.hasArg("flip");
  cfg.invertColors = web.hasArg("inv");
  xSemaphoreGive(stateMutex);
  settingsSave();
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
  bool ok = haSetTarget(t);
  String out = "ok=" + String(ok ? "1" : "0") + "\ncode=" + String(lastSetCode) + "\nresp=" + lastSetResp +
               "\nurl=" + cfg.haUrl + "/api/services/climate/set_temperature" +
               "\nentity=" + cfg.climateEntity + "\ntoken_len=" + String(cfg.haToken.length());
  web.send(200, "text/plain", out);
}

// Diagnostic for standalone mode: forces a fresh login + device lookup against the
// ThermoMaven cloud right now, and reports exactly what happened. Lets the account
// setup be checked from curl/a browser without waiting for the next poll cycle.
static void handleDebugTmLogin() {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  tm = TmState();  // force a clean login, not "already logged in from last time"
  xSemaphoreGive(stateMutex);
  tmLastErr = "";
  bool loginOk = tmLogin();
  bool devOk = loginOk && tmFetchDevices();
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  String deviceId = tm.deviceId, deviceModel = tm.deviceModel;
  String region = cfg.tmRegion, mode = cfg.tmMode;
  bool emailSet = cfg.tmEmail.length(), passSet = cfg.tmPassword.length();
  xSemaphoreGive(stateMutex);
  String out = "mode=" + mode + "\nregion=" + region + " (" + tmApiBase() + ")" +
               "\nemail_set=" + String(emailSet ? "yes" : "no") +
               "\npassword_set=" + String(passSet ? "yes" : "no") +
               "\nlogin_ok=" + String(loginOk ? "1" : "0") +
               "\ndevice_found=" + String(devOk ? "1" : "0") +
               "\ndevice_id=" + deviceId + "\ndevice_model=" + deviceModel +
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

// A friendly page around /screen.bmp: full-size, auto-refreshing, with a caption and a
// direct "save image" link -- meant for grabbing a quick shot of the cook to post or
// text to someone, rather than reading raw pixel data.
static void handleShare() {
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
  html += "<p style='color:#9aa3b2;font-size:13px'>Last updated <span id='ts'>just now</span> &middot; "
          "Current " + (isnan(snap.current) ? String("--") : String(snap.current, 0)) + "&deg;F, target " +
          (isnan(snap.target) ? String("--") : String(snap.target, 0)) + "&deg;F</p>";
  html += "<p><a href='/screen.bmp' download='thermomaven.bmp'>Save image</a> &middot; "
          "<a href=\"javascript:document.getElementById('shot').src='/screen.bmp?'+Date.now()\">Refresh</a> "
          "&middot; <a href='/'>Back</a></p>";
  html += "</main></body></html>";
  web.send(200, "text/html", html);
}

// Screen mirror: reads the ILI9341's own GRAM back over the TFT's MISO line (the
// standard CYD wires it up, so this needs no extra hardware) and streams it out as a
// 24-bit BMP. Lets a remote session see exactly what's on the physical screen right
// now without anyone standing in front of it.
static void handleScreenBmp() {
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
      uint8_t r = (p >> 11) & 0x1F, g = (p >> 5) & 0x3F, b = p & 0x1F;
      uint8_t r8 = (r * 255) / 31, g8 = (g * 255) / 63, b8 = (b * 255) / 31;
      // readRect() returns raw GRAM content, which does not reflect the ILI9341's
      // hardware display-inversion register -- invert here too so the mirror matches
      // what the panel actually shows.
      if (cfg.invertColors) { r8 = 255 - r8; g8 = 255 - g8; b8 = 255 - b8; }
      rowOut[x * 3 + 0] = b8;
      rowOut[x * 3 + 1] = g8;
      rowOut[x * 3 + 2] = r8;
    }
    web.sendContent((const char *)rowOut, rowBytes);
  }
}

static void startServices() {
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  web.on("/", handleRoot);
  web.on("/settings", HTTP_POST, handleSettingsPost);
  web.on("/recalibrate", HTTP_POST, handleRecalibrate);
  web.on("/debug/settemp", HTTP_POST, handleDebugSetTemp);
  web.on("/debug/tmlogin", HTTP_GET, handleDebugTmLogin);
  web.on("/debug/tmcert", HTTP_GET, handleDebugTmCert);
  web.on("/screen.bmp", HTTP_GET, handleScreenBmp);
  web.on("/share", HTTP_GET, handleShare);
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
void setup() {
  Serial.begin(115200);
  stateMutex = xSemaphoreCreateMutex();
  for (int i = 0; i < 16; i++) tmDeviceSn += "0123456789abcdef"[random(16)];
  tft.init();
  settingsLoad();
  applyRotation();
  applyInversion();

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
  static lv_indev_drv_t indevDrv;
  lv_indev_drv_init(&indevDrv);
  indevDrv.type = LV_INDEV_TYPE_POINTER;
  indevDrv.read_cb = lvTouch;
  lv_indev_drv_register(&indevDrv);
  lv_obj_set_style_bg_color(lv_scr_act(), lv_color_black(), 0);

  showMessage("ThermoMaven", "Connecting to WiFi...");
  TouchWifiProvisioner::setOnDisconnected([]() {
    wifiUp = false;
    if (!pickerOpen) drawCookScreen();
  });
  TouchWifiProvisioner::begin(lv_scr_act(), HOSTNAME, [](const String &ip) {
    wifiUp = true;
    pickerOpen = false;
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");  // standalone mode's request signing needs real wall-clock time
    if (!servicesUp) startServices();
    static bool pollTaskStarted = false;
    if (!pollTaskStarted) {
      pollTaskStarted = true;
      xTaskCreatePinnedToCore(haPollTask, "haPoll", 8192, nullptr, 1, nullptr, 0);
    }
    drawCookScreen();
  });
  lv_obj_invalidate(lv_scr_act());
  lv_timer_handler();
}

void loop() {
  TouchWifiProvisioner::loop();
  static uint32_t lvKids = 0;
  if (!wifiUp) {
    uint32_t k = lv_obj_get_child_cnt(lv_scr_act());
    if (k != lvKids) { lvKids = k; if (k) lv_obj_invalidate(lv_scr_act()); }
  }
  if (!wifiUp || pickerOpen) lv_timer_handler();
  if (servicesUp) { web.handleClient(); ElegantOTA.loop(); }

  if (!wifiUp || pickerOpen) return;

  // HA polling runs on its own core (haPollTask); here we just redraw when it has
  // actually written something new, plus a periodic forced redraw so the WiFi/HA dot's
  // "stale" state still updates. A full tft.fillScreen() every iteration would just
  // flicker the screen for no reason.
  static uint32_t lastDraw = 0;
  static CookStatus lastDrawn;
  static bool haveLastDrawn = false;
  if (!keypadOpen && millis() - lastDraw > 300) {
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
                   snap.cookState != lastDrawn.cookState || snap.haOk != lastDrawn.haOk;
    static uint32_t lastForced = 0;
    bool forced = millis() - lastForced > 4000;
    if (changed || forced) {
      drawCookScreen();
      lastDrawn = snap;
      haveLastDrawn = true;
      lastForced = millis();
    }
  }

  int x, y;
  if (getTap(x, y)) {
    if (keypadOpen) handleKeypadTap(x, y);
    else handleCookTap(x, y);
  }
}
