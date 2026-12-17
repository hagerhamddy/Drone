#pragma once
// ============================================================================
// display.h - SSD1306 init, boot screen and the 10 Hz UI (section 5.6).
//
// displayInit()/displayBootScreen() run in setup() before the tasks exist.
// After that ONLY displayTask touches the OLED/Wire, so controlTask is never
// blocked by I2C traffic.
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "protocol.h"
#include "sticks.h"
#include "comms.h"

// clkDuring = clkAfter = 400 kHz so the library does not drop the bus to 100 kHz after each frame.
static Adafruit_SSD1306 g_oled(OLED_W, OLED_H, &Wire, -1, 400000UL, 400000UL);
static bool g_oledOk = false;

// Init I2C + OLED. Wire.begin is done here (periphBegin=false avoids a double begin).
// Returns false (and only prints a warning) if the OLED is missing.
static inline bool displayInit() {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);
  g_oledOk = g_oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (!g_oledOk) {
    Serial.println(F("WARNING: OLED not found - running without display"));
    return false;
  }
  g_oled.setTextWrap(false);
  g_oled.setTextColor(SSD1306_WHITE);
  g_oled.clearDisplay();
  g_oled.display();
  return true;
}

// Draw text horizontally centred (default 6x8 font scaled by 'size').
static inline void drawCentered(const char* s, int y, uint8_t size) {
  int w = (int)strlen(s) * 6 * size;
  int x = (OLED_W - w) / 2;
  if (x < 0) x = 0;
  g_oled.setTextSize(size);
  g_oled.setCursor(x, y);
  g_oled.print(s);
}

// Boot screen: "CONTROLLER", this board's MAC, "UNCALIBRATED" if applicable.
// Caller waits BOOT_SCREEN_MS afterwards (setup() only).
static inline void displayBootScreen(const uint8_t mac[6], bool uncalibrated) {
  if (!g_oledOk) return;
  char buf[24];
  g_oled.clearDisplay();
  g_oled.setTextColor(SSD1306_WHITE);
  drawCentered("CONTROLLER", 4, 2);
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  drawCentered(buf, 30, 1);
  if (uncalibrated) drawCentered("UNCALIBRATED", 46, 1);
  g_oled.display();
}

// Draw one complete UI frame (called every 100 ms by displayTask).
static inline void displayDrawUI() {
  if (!g_oledOk) return;

  StickSnapshot sn = sticksGetSnapshot();
  TelemShared   t  = commsGetTelem();
  const uint32_t now = millis();                       // read AFTER the snapshot copies
  const LinkState ls = commsLinkState(t, now);
  const bool linkOk = (ls == LINK_OK);

  // Copy fields out of the packed struct by value (never bind references to them).
  TelemetryPacket tp = t.pkt;
  const bool  tArmed = tp.armed;
  const bool  tFail  = tp.failsafe;
  const bool  tLow   = tp.lowBattAlert;
  const float volt   = tp.voltage;
  const float amps   = tp.current;
  const float watts  = tp.watts;
  const float mah    = tp.mahUsed;
  const uint16_t secs = tp.secondsLeft;
  const bool  swSent = sn.pkt.armSwitch;
  const uint16_t thr = sn.pkt.throttle;

  char buf[32];
  g_oled.clearDisplay();
  g_oled.setTextColor(SSD1306_WHITE);
  g_oled.setTextSize(1);

  // ---- y=0: status (left) + RSSI (right) ----
  const char* st;
  if (!g_radioOk)              st = "RADIO ERR";
  else if (sn.bootLock)        st = "SET SW DISARM";
  else if (ls == LINK_WAITING) st = "WAITING DRONE";
  else if (ls == LINK_LOST)    st = "NO TELEM";
  else if (tFail)              st = "FAILSAFE";
  else if (tArmed)             st = "ARMED";
  else                         st = "DISARMED";
  g_oled.setCursor(0, 0);
  g_oled.print(st);
  if (linkOk) snprintf(buf, sizeof(buf), "%ddBm", (int)t.rssi);
  else        snprintf(buf, sizeof(buf), "--");
  g_oled.setCursor(OLED_W - (int)strlen(buf) * 6, 0);
  g_oled.print(buf);

  // ---- y=11: remaining time MM:SS (size 3) ----
  if (linkOk) {
    uint16_t s = (secs > 5999) ? 5999 : secs;          // clamp to 99:59
    snprintf(buf, sizeof(buf), "%02u:%02u", (unsigned)(s / 60), (unsigned)(s % 60));
  } else {
    snprintf(buf, sizeof(buf), "--:--");
  }
  drawCentered(buf, 11, 3);

  // ---- y=38: voltage / current ----
  if (linkOk) snprintf(buf, sizeof(buf), "%.2fV   %.1fA", (double)volt, (double)amps);
  else        snprintf(buf, sizeof(buf), "--.--V   --.-A");
  drawCentered(buf, 38, 1);

  // ---- y=47: watts / mAh ----
  if (linkOk) snprintf(buf, sizeof(buf), "%dW   %dmAh", (int)lroundf(watts), (int)lroundf(mah));
  else        snprintf(buf, sizeof(buf), "--W   ---mAh");
  drawCentered(buf, 47, 1);

  // ---- y=56: hint / warning line ----
  // "ARM REFUSED" detection: switch sent as ARM, drone says not armed, link OK, > 1.5 s.
  static bool     refuseTiming = false;
  static uint32_t refuseSince  = 0;
  const bool refuseCond = linkOk && swSent && !tArmed;
  if (refuseCond) { if (!refuseTiming) { refuseTiming = true; refuseSince = now; } }
  else            { refuseTiming = false; }
  const bool refused = refuseCond && (uint32_t)(now - refuseSince) > ARM_REFUSE_MS;

  const char* warn = nullptr;
  bool flash = false;
  if (linkOk && tLow) {
    warn  = "LOW BATT - LAND NOW";
    flash = (((now / 250UL) & 1UL) == 0UL);            // 2 Hz: 250 ms on / 250 ms off
  } else if (refused) {
    // Alternate once a second between the verdict and the reason (both centred).
    if (((now / 1000UL) & 1UL) == 0UL) warn = "ARM REFUSED";
    else warn = (thr > THROTTLE_ARM_LIMIT) ? "LOWER THROTTLE" : "CYCLE ARM SWITCH";
  } else if (commsAckFailActive()) {
    warn = "NO ACK";
  }
  if (warn) drawCentered(warn, 56, 1);

  // Invert the whole display on the flash phase (command sent only on change).
  static bool inverted = false;
  if (flash != inverted) { g_oled.invertDisplay(flash); inverted = flash; }

  g_oled.display();
}
