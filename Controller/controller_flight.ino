// ============================================================================
// controller_flight.ino - handheld quadcopter CONTROLLER (ESP32-WROOM-32U)
//
// LIBRARIES (Library Manager): "Adafruit SSD1306", "Adafruit GFX Library"
//   (Adafruit BusIO installs automatically). Built-ins: WiFi, esp_now,
//   esp_wifi, Wire, Preferences. Nothing else.
//
// BOARD SETTINGS (Arduino IDE 2.3.x): ESP32 Arduino Core 3.x (3.3.x ok),
//   Board "ESP32 Dev Module", Upload Speed 115200,
//   Serial Monitor 115200 baud, line ending "Newline".
//
// FIRST-RUN PROCEDURE:
//   1. Upload, open Serial Monitor. Note the controller MAC (text + C array).
//   2. Type "info". Confirm the drone MAC (default 68:EE:8F:4C:F8:7C); if the
//      drone prints a different "DRONE MAC", use: dronemac AA:BB:CC:DD:EE:FF
//   3. Type "cal" and follow the prompts (switch must be in DISARM).
//   4. Type "joy" and check directions; fix wrong ones with: inv thr|yaw|pit|rol
//   5. Optionally paste the controller MAC into the drone code to lock it.
//
// ARCHITECTURE: controlTask (Core 1, prio 3, 50 Hz, vTaskDelayUntil) reads
//   sticks and sends ControlPackets. displayTask (Core 0, prio 1, 10 Hz) draws
//   the OLED. loop() runs the serial console and 1 Hz / 2 s housekeeping.
//   The drone is the single authority for arming; the controller only sends
//   armSwitch=false until the boot lock releases.
// ============================================================================
#include <Arduino.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include "config.h"
#include "protocol.h"
#include "sticks.h"
#include "comms.h"
#include "storage.h"
#include "display.h"

// ---------------------------------------------------------------------------
// Console state (loop task only, except where noted)
// ---------------------------------------------------------------------------
static char     g_line[96];
static uint8_t  g_lineLen = 0;
static bool     g_joy = false;            // live stick stream
static uint32_t g_joyIgnoreUntil = 0;     // ignore the Enter that started "joy"
static bool     g_debug = false;          // 2 Hz status line
static uint32_t g_resetArmedAt = 0;       // millis() of the "reset" command (0 = none)
static uint16_t g_txRate = 0;             // control packets handed to the radio per second
static uint16_t g_telemRate = 0;          // telemetry packets per second

// ===========================================================================
// controlTask - Core 1, priority 3, strict CONTROL_RATE_HZ. NEVER blocks on
// OLED, Serial, flash or telemetry, and never prints.
// ===========================================================================
static void controlTask(void*) {
  const TickType_t period = max((TickType_t)1, (TickType_t)pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  TickType_t lastWake = xTaskGetTickCount();
  static StickSnapshot snap;
  static uint32_t counter = 0;      // packetCounter of the last packet handed to the radio

  for (;;) {
    vTaskDelayUntil(&lastWake, period);

    // If we overran by a full period or more, resync instead of sending
    // back-to-back packets to "catch up".
    TickType_t nowTick = xTaskGetTickCount();
    if ((TickType_t)(nowTick - lastWake) >= period) lastWake = nowTick;

    if (g_calibrating) continue;    // calibration owns the ADC and TX is paused

    sticksUpdate(millis(), snap);                 // read, smooth, map, switch, boot lock
    snap.pkt.packetCounter = counter + 1;         // next sequence number
    sticksPublish(snap);                          // snapshot for display / console

    // Counter advances only when the packet was really handed to the radio, so
    // gaps seen by the drone mean over-the-air loss.
    if (commsSend(&snap.pkt) == ESP_OK) counter++;
  }
}

// ===========================================================================
// displayTask - Core 0, priority 1, 10 Hz.
// ===========================================================================
static void displayTask(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(DISPLAY_PERIOD_MS);
  for (;;) {
    displayDrawUI();
    vTaskDelayUntil(&lastWake, period);
  }
}

// ===========================================================================
// Console helpers
// ===========================================================================

// Print the command list.
static void printHelp() {
  Serial.println(F("Commands (case-insensitive):"));
  Serial.println(F("  help                         this list"));
  Serial.println(F("  mac                          controller MAC (text + C array)"));
  Serial.println(F("  info                         chip, core, MACs, calibration"));
  Serial.println(F("  joy                          live 10 Hz stick stream (any key stops)"));
  Serial.println(F("  cal                          calibrate sticks (switch must be DISARM)"));
  Serial.println(F("  inv thr|yaw|pit|rol          toggle axis inversion and save"));
  Serial.println(F("  dronemac AA:BB:CC:DD:EE:FF   set + save drone MAC"));
  Serial.println(F("  debug                        toggle 2 Hz status line"));
  Serial.println(F("  reset                        erase saved cal/MAC (then 'reset yes' within 10 s)"));
}

// Print the calibration table.
static void printCal() {
  AxisCal c[AX_COUNT];
  bool stored;
  sticksGetCal(c, &stored);
  Serial.printf("Calibration: %s\n", stored ? "stored/valid" : "UNCALIBRATED - run cal");
  for (uint8_t i = 0; i < AX_COUNT; i++) {
    Serial.printf("  %s min=%ld max=%ld ctr=%ld inv=%d\n", AXIS_NAMES[i],
                  (long)c[i].minV, (long)c[i].maxV, (long)c[i].ctr, (int)c[i].inv);
  }
}

// "info" command.
static void cmdInfo() {
  Serial.printf("Chip: %s rev %d, %d MHz, flash %u KB\n", ESP.getChipModel(), (int)ESP.getChipRevision(),
                (int)ESP.getCpuFreqMHz(), (unsigned)(ESP.getFlashChipSize() / 1024));
  Serial.printf("Arduino-ESP32 core: %d.%d.%d  IDF: %s\n", (int)ESP_ARDUINO_VERSION_MAJOR,
                (int)ESP_ARDUINO_VERSION_MINOR, (int)ESP_ARDUINO_VERSION_PATCH, ESP.getSdkVersion());
  commsPrintMac(g_ownMac, "Controller MAC", "controllerMac");
  uint8_t dm[6];
  portENTER_CRITICAL(&g_commMux); memcpy(dm, g_droneMac, 6); portEXIT_CRITICAL(&g_commMux);
  Serial.printf("Drone MAC: %02X:%02X:%02X:%02X:%02X:%02X (channel %d)\n", dm[0], dm[1], dm[2], dm[3], dm[4], dm[5], (int)WIFI_CHANNEL);
  Serial.printf("Radio: %s  Control rate: %u Hz\n", g_radioOk ? "OK" : "ERROR", (unsigned)CONTROL_RATE_HZ);
  printCal();
}

// Parse "AA:BB:CC:DD:EE:FF" (any case). Returns false on any malformed input.
static bool parseMac(const char* s, uint8_t out[6]) {
  unsigned v[6];
  char tail;
  int n = sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x%c", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &tail);
  if (n != 6) return false;                 // 7 would mean trailing garbage
  bool allZero = true;
  for (int i = 0; i < 6; i++) { out[i] = (uint8_t)v[i]; if (v[i]) allZero = false; }
  if (allZero) return false;
  if (out[0] & 0x01) return false;          // multicast/broadcast cannot be a unicast peer
  return true;
}

// "dronemac" command.
static void cmdDroneMac(const char* arg) {
  uint8_t m[6];
  if (!arg || !parseMac(arg, m)) {
    Serial.println(F("Usage: dronemac AA:BB:CC:DD:EE:FF  (unicast MAC)"));
    return;
  }
  bool ok = commsSetDroneMac(m);
  bool saved = storageSaveMac(m);
  Serial.printf("Drone MAC set to %02X:%02X:%02X:%02X:%02X:%02X  peer:%s  saved:%s\n", m[0], m[1], m[2], m[3], m[4], m[5],
                ok ? "OK" : "FAILED(retrying)", saved ? "yes" : "NO");
}

// "inv" command.
static void cmdInv(const char* arg) {
  int ax = -1;
  if (arg) {
    if (!strcmp(arg, "thr")) ax = AX_THR;
    else if (!strcmp(arg, "yaw")) ax = AX_YAW;
    else if (!strcmp(arg, "pit")) ax = AX_PIT;
    else if (!strcmp(arg, "rol")) ax = AX_ROL;
  }
  if (ax < 0) { Serial.println(F("Usage: inv thr|yaw|pit|rol")); return; }
  bool v = sticksToggleInv((uint8_t)ax);
  bool saved = storageSaveInv();
  Serial.printf("%s inversion now %s (saved:%s)\n", AXIS_NAMES[ax], v ? "ON" : "OFF", saved ? "yes" : "NO");
}

// "cal" command: refuses if the drone may be armed, otherwise runs the
// blocking procedure with TX paused (the drone will failsafe meanwhile).
static void cmdCal() {
  TelemShared t = commsGetTelem();
  LinkState ls = commsLinkState(t, millis());
  TelemetryPacket tp = t.pkt;
  const bool droneArmed = tp.armed;
  // Only FRESH telemetry counts: stale telemetry means the link is down and the drone has failsafed.
  if (ls == LINK_OK && droneArmed) {
    Serial.println(F("CAL REFUSED: drone reports ARMED. Disarm first."));
    return;
  }
  if (digitalRead(PIN_ARM_SW) == LOW) {
    Serial.println(F("CAL REFUSED: arm switch is in the ARM position. Set it to DISARM."));
    return;
  }
  Serial.println(F("Calibration started. Packet transmission is PAUSED (drone will failsafe)."));
  g_calibrating = true;
  delay(60);                                   // let controlTask finish its current cycle
  AxisCal res[AX_COUNT];
  bool ok = sticksCalibrate(res);
  if (ok) {
    sticksApplyCal(res, true);
    g_filterReset = true;
    bool saved = storageSaveCal();
    Serial.printf("Calibration OK, applied, saved:%s\n", saved ? "yes" : "NO");
    printCal();
  } else {
    Serial.println(F("Calibration FAILED - previous calibration kept. Run cal again."));
  }
  g_calibrating = false;                       // controlTask resumes
  while (Serial.available()) Serial.read();    // drop keys typed during cal
}

// "reset" / "reset yes" commands.
static void cmdReset(const char* arg) {
  uint32_t now = millis();
  if (arg && !strcmp(arg, "yes")) {
    if (g_resetArmedAt != 0 && (uint32_t)(now - g_resetArmedAt) <= RESET_CONFIRM_MS) {
      g_resetArmedAt = 0;
      bool ok = storageReset();
      Serial.printf("Saved data erased (%s). Defaults restored. *** UNCALIBRATED - run cal ***\n", ok ? "ok" : "NVS error");
    } else {
      Serial.println(F("Type 'reset' first, then 'reset yes' within 10 s."));
    }
    return;
  }
  g_resetArmedAt = now ? now : 1;
  Serial.println(F("This erases calibration and the saved drone MAC. Type 'reset yes' within 10 s to confirm."));
}

// One "joy" stream line (reads only the snapshot published by controlTask).
static void printJoyLine() {
  StickSnapshot s = sticksGetSnapshot();
  const unsigned thr = s.pkt.throttle;
  const int yaw = s.pkt.yaw, pit = s.pkt.pitch, rol = s.pkt.roll;
  const int arm = s.pkt.armSwitch;
  const unsigned long cnt = (unsigned long)s.pkt.packetCounter;
  Serial.printf("RAW T%4d Y%4d P%4d R%4d | SM T%4d Y%4d P%4d R%4d | MAP T%4d Y%4d P%4d R%4d | SW:%s LOCK:%d | PKT thr=%u yaw=%d pit=%d rol=%d arm=%d cnt=%lu\n",
                s.raw[0], s.raw[1], s.raw[2], s.raw[3],
                s.smooth[0], s.smooth[1], s.smooth[2], s.smooth[3],
                s.mapped[0], s.mapped[1], s.mapped[2], s.mapped[3],
                s.swArm ? "ARM" : "DISARM", (int)s.bootLock, thr, yaw, pit, rol, arm, cnt);
}

// One 2 Hz debug status line (floats are fine at this rate).
static void printDebugLine() {
  TelemShared t = commsGetTelem();
  CommsStats cs = commsGetStats();
  StickSnapshot s = sticksGetSnapshot();
  LinkState ls = commsLinkState(t, millis());
  TelemetryPacket tp = t.pkt;
  const float v = tp.voltage, a = tp.current, w = tp.watts, mah = tp.mahUsed;
  const unsigned left = tp.secondsLeft;
  const int armed = tp.armed, fs = tp.failsafe, low = tp.lowBattAlert;
  const char* ln = (ls == LINK_OK) ? "OK" : (ls == LINK_LOST ? "LOST" : "WAITING");
  Serial.printf("[DBG] link=%s tx=%u/s ackFail=%lu(consec %u) txErr=%lu tel=%u/s rssi=%d V=%.2f A=%.1f W=%.0f mAh=%.0f left=%us armed=%d fs=%d lowB=%d | sw=%s lock=%d radio=%s\n",
                ln, (unsigned)g_txRate, (unsigned long)cs.ackFail, (unsigned)cs.consecFail, (unsigned long)cs.txErr,
                (unsigned)g_telemRate, (int)t.rssi, (double)v, (double)a, (double)w, (double)mah, left, armed, fs, low,
                s.swArm ? "ARM" : "DISARM", (int)s.bootLock, g_radioOk ? "OK" : "ERR");
}

// Dispatch one complete console line.
static void handleLine(char* line) {
  for (char* p = line; *p; ++p) *p = (char)tolower((unsigned char)*p);
  char* cmd = strtok(line, " \t");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " \t");

  if (!strcmp(cmd, "help"))        printHelp();
  else if (!strcmp(cmd, "mac"))    commsPrintMac(g_ownMac, "Controller MAC", "controllerMac");
  else if (!strcmp(cmd, "info"))   cmdInfo();
  else if (!strcmp(cmd, "joy")) {
    Serial.println(F("EXPECTED: throttle UP -> rises | yaw RIGHT -> + | pitch FORWARD -> + | roll RIGHT -> +. Wrong sign? use: inv thr|yaw|pit|rol"));
    Serial.println(F("(press any key to stop)"));
    g_joy = true;
    g_joyIgnoreUntil = millis() + 300;       // ignore the line terminator of this command
  }
  else if (!strcmp(cmd, "cal"))      cmdCal();
  else if (!strcmp(cmd, "inv"))      cmdInv(a1);
  else if (!strcmp(cmd, "dronemac")) cmdDroneMac(a1);
  else if (!strcmp(cmd, "debug")) {
    g_debug = !g_debug;
    Serial.printf("debug stream %s\n", g_debug ? "ON" : "OFF");
  }
  else if (!strcmp(cmd, "reset"))    cmdReset(a1);
  else Serial.println(F("Unknown command. Type: help"));
}

// Non-blocking line reader.
static void serialPoll() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (g_joy) {                              // any key stops the joy stream
      if ((int32_t)(millis() - g_joyIgnoreUntil) >= 0) {
        g_joy = false;
        g_lineLen = 0;
        Serial.println(F("joy stopped"));
      }
      continue;
    }
    if (ch == '\r' || ch == '\n') {
      if (g_lineLen > 0) {
        g_line[g_lineLen] = 0;
        g_lineLen = 0;
        handleLine(g_line);
      }
    } else if (g_lineLen < sizeof(g_line) - 1) {
      g_line[g_lineLen++] = ch;
    } else {
      g_lineLen = 0;                          // overlong line: discard
    }
  }
}

// ===========================================================================
// setup()
// ===========================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  Serial.println();
  Serial.println(F("=== QUADCOPTER CONTROLLER (controller_flight) ==="));

  sticksInit();            // ADC 12-bit/11dB, switch pin, defaults, boot lock ON
  storageLoad();           // calibration + drone MAC from NVS (warns if uncalibrated)
  bool oled = displayInit();

  commsReadOwnMac();
  commsPrintMac(g_ownMac, "CONTROLLER MAC", "controllerMac");
  commsBringUp();          // on failure prints the error; loop() retries every 2 s

  bool stored;
  AxisCal tmp[AX_COUNT];
  sticksGetCal(tmp, &stored);
  if (!stored) Serial.println(F("*** UNCALIBRATED - run cal ***"));

  // 2.5 s boot screen BEFORE the tasks exist, so nothing else touches I2C.
  if (oled) {
    displayBootScreen(g_ownMac, !stored);
    delay(BOOT_SCREEN_MS);
  }

  if (xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 3, nullptr, 1) != pdPASS)
    Serial.println(F("FATAL: controlTask creation failed"));
  if (oled) {
    if (xTaskCreatePinnedToCore(displayTask, "display", 4096, nullptr, 1, nullptr, 0) != pdPASS)
      Serial.println(F("WARNING: displayTask creation failed"));
  }
  Serial.println(F("Ready. Type 'help'."));
}

// ===========================================================================
// loop() - serial console + housekeeping (lowest priority, may block safely)
// ===========================================================================
void loop() {
  static uint32_t lastRate = 0, lastRetry = 0, lastJoy = 0, lastDbg = 0;
  static uint32_t prevTxOk = 0, prevRx = 0;
  const uint32_t now = millis();

  serialPoll();

  // 1 Hz: tx / telemetry rates
  if ((uint32_t)(now - lastRate) >= 1000) {
    lastRate = now;
    CommsStats cs = commsGetStats();
    TelemShared t = commsGetTelem();
    g_txRate = (uint16_t)(cs.txOk - prevTxOk);
    g_telemRate = (uint16_t)(t.rxCount - prevRx);
    prevTxOk = cs.txOk;
    prevRx = t.rxCount;
  }

  // Radio retry every 2 s while init/add_peer has failed
  if (!g_radioOk && (uint32_t)(now - lastRetry) >= RADIO_RETRY_MS) {
    lastRetry = now;
    if (commsBringUp()) Serial.println(F("Radio recovered."));
  }

  // 10 Hz joy stream
  if (g_joy && (uint32_t)(now - lastJoy) >= 100) {
    lastJoy = now;
    printJoyLine();
  }

  // 2 Hz debug stream
  if (g_debug && (uint32_t)(now - lastDbg) >= 500) {
    lastDbg = now;
    printDebugLine();
  }

  delay(5);
}
