// Minimal isolated touch test for BOARD_CYD40 -- no WiFi, no LVGL, nothing else.
// Just reads raw touch pressure continuously and prints it, to find out whether the
// touch controller works at all in total isolation from the rest of the firmware.
#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <TFT_eSPI.h>

static TFT_eSPI tft = TFT_eSPI();

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("[touchtest] booting");
  // Matches the REAL firmware's (and CYD-PhotoFrame's) init order: display/touch
  // bus up first, WiFi brought up afterward -- the previous version of this test
  // did WiFi.mode(WIFI_STA) BEFORE tft.init(), which is the opposite order from
  // what main.cpp actually does, so it wasn't a faithful reproduction.
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Touch test - press anywhere", 10, 10, 2);
  Serial.printf("[touchtest] tft.width()=%d tft.height()=%d\n", tft.width(), tft.height());
  Serial.println("[touchtest] pre-WiFi: tap now for a few seconds");
}

void loop() {
  static unsigned long bootMs = millis();
  unsigned long elapsed = millis() - bootMs;
  // First 5s: no WiFi at all (baseline). At 5s: bring up WiFi STA, same call
  // TouchWifiProvisioner::begin() makes. At 13s: turn WiFi back off, to see
  // whether touch recovers once the radio is off again.
  static int phase = 0;
  if (elapsed > 5000 && phase == 0) {
    phase = 1;
    WiFi.mode(WIFI_STA);
    Serial.println("[touchtest] WiFi.mode(WIFI_STA) -- radio on now");
  }
  if (elapsed > 13000 && phase == 1) {
    phase = 2;
    WiFi.mode(WIFI_OFF);
    Serial.println("[touchtest] WiFi.mode(WIFI_OFF) -- radio off now");
  }
  uint16_t z = tft.getTouchRawZ();
  uint16_t x = 0, y = 0;
  bool pressed = z >= 400;
  if (pressed) tft.getTouchRaw(&x, &y);
  Serial.printf("[touchtest] t=%lu phase=%d z=%u pressed=%d x=%u y=%u\n", elapsed, phase, z, pressed, x, y);
  delay(100);
}
