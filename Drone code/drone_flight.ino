/*
 * ============================================================================
 *  F450 Quadcopter Flight Firmware - ESP32-S3-DevKitC-1 (Arduino-ESP32 Core 3.x)
 * ============================================================================
 *  Folder must be named  drone_flight  and contain all of these files:
 *    drone_flight.ino  config.h  protocol.h  shared.h  pid.h  imu.h  motors.h
 *    power.h  comms.h  logger.h
 *
 *  LIBRARIES: none to install (Wire, SPI, SD, FS, WiFi, esp_now all ship with the core).
 *
 *  ARDUINO IDE: Board "ESP32S3 Dev Module", USB CDC On Boot = Enabled (native USB port),
 *               PSRAM Disabled, Serial Monitor 115200 / Newline.
 *
 *  TASK LAYOUT
 *    Core 1  flightTask (prio 5, 500 Hz): MPU-6050 -> complementary filter -> cascaded PID
 *            -> X-mixer -> ESC PWM, plus all arming / failsafe interlocks.
 *    Core 0  powerTask  (prio 3, 100 Hz): ADC voltage/current, Coulomb counting, battery ML.
 *    Core 0  ioTask     (prio 2): ESP-NOW telemetry, SD logging, serial console.
 *    (ESP-NOW receive runs in the Wi-Fi task, also on Core 0.)
 *
 *  FIRST-TIME PROCEDURE
 *    1. Flash with DRY_RUN = 1 (config.h). Motors can NEVER spin. Use USB only.
 *    2. Type  d  in the Serial Monitor. Tilt the drone by hand and confirm the signs
 *       printed (see the notes at the bottom of this file).
 *    3. Only then set DRY_RUN = 0, remove propellers, and test arming with the controller.
 *    4. Fly only on a tether / in a safe area. Gains are untuned starting points.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "protocol.h"
#include "shared.h"
#include "pid.h"
#include "imu.h"
#include "motors.h"
#include "power.h"
#include "comms.h"
#include "logger.h"

// Runtime-tunable gains (console command `g`).
static PidGains g_rateRP  = {RATE_RP_KP, RATE_RP_KI, RATE_RP_KD};
static PidGains g_rateYaw = {RATE_YAW_KP, RATE_YAW_KI, 0.0f};
static volatile float g_angleKp = ANGLE_KP;

static bool g_debug = false;

// ============================================================================
//  CORE 1: REAL-TIME FLIGHT LOOP
// ============================================================================
static bool batteryOkToArm() {
#if DRY_RUN
  return true;   // bench testing on USB power
#else
  return g_power.batteryPresent && g_power.voltage >= MIN_ARM_VOLTAGE_V;
#endif
}

static void flightTask(void*) {
  PidState pidRoll, pidPitch, pidYaw;
  uint16_t out[4] = {MOTOR_DISARMED_US, MOTOR_DISARMED_US, MOTOR_DISARMED_US, MOTOR_DISARMED_US};
  bool armed = false;
  bool armReady = false;            // true once the switch was seen in DISARM (needed to arm)
  uint8_t imuFails = 0;
  uint32_t prevUs = micros();
  TickType_t lastWake = xTaskGetTickCount();
  TickType_t period = pdMS_TO_TICKS(LOOP_PERIOD_MS);
  if (period < 1) period = 1;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    const uint32_t t0 = micros();
    const float dt = clampf((t0 - prevUs) * 1e-6f, 0.0005f, 0.02f);
    prevUs = t0;

    // ---- 1. Sensors ---------------------------------------------------------
    ImuSample s;
    if (imuRead(s)) { imuFails = 0; attitudeUpdate(g_att, s, dt); }
    else if (imuFails < 255) imuFails++;
    const bool imuHealthy = g_imuCalOk && (imuFails < IMU_FAIL_LIMIT);

    // ---- 2. Control link ------------------------------------------------------
    ControlPacket cp = {};
    uint32_t ageMs = 0;
    const bool haveRx = commsGetControl(cp, ageMs);
    const bool linkOk = haveRx && (ageMs <= FAILSAFE_TIMEOUT_MS);

    int thr = 1000, rollS = 0, pitchS = 0, yawS = 0;
    bool sw = false;
    if (linkOk) {
      thr    = clampi((int)cp.throttle, 1000, 2000);
      rollS  = deadbandI(clampi(cp.roll,  -500, 500), STICK_DEADBAND);
      pitchS = deadbandI(clampi(cp.pitch, -500, 500), STICK_DEADBAND);
      yawS   = deadbandI(clampi(cp.yaw,   -500, 500), STICK_DEADBAND);
      sw     = cp.armSwitch;
    }

    // ---- 3. Arm / disarm state machine -----------------------------------------
    uint8_t block = 0;
    if (!armed) {
      if (!linkOk) armReady = false;     // any link loss requires a fresh DISARM->ARM toggle
      else if (!sw) armReady = true;

      if (!linkOk)                      block |= BLK_NO_LINK;
      if (thr > ARM_MAX_THROTTLE_US)    block |= BLK_THROTTLE;
      if (!armReady)                    block |= BLK_SWITCH;
      if (!imuHealthy)                  block |= BLK_IMU;
      if (!batteryOkToArm())            block |= BLK_BATT;
      if (fabsf(g_att.roll) > ARM_MAX_TILT_DEG || fabsf(g_att.pitch) > ARM_MAX_TILT_DEG) block |= BLK_TILT;

      if (sw && block == 0) {            // all interlocks satisfied + switch just went to ARM
        armed = true;
        armReady = false;
        pidReset(pidRoll); pidReset(pidPitch); pidReset(pidYaw);
      }
    } else {
      bool disarm = false;
      if (!linkOk)            disarm = true;   // FAILSAFE: signal lost > 500 ms
      else if (!sw)           disarm = true;   // switch back to DISARM
      else if (!imuHealthy)   disarm = true;
      else if (CRASH_DISARM && (fabsf(g_att.roll) > CRASH_ANGLE_DEG || fabsf(g_att.pitch) > CRASH_ANGLE_DEG)) disarm = true;
      if (disarm) {
        armed = false;
        armReady = false;
        pidReset(pidRoll); pidReset(pidPitch); pidReset(pidYaw);
      }
    }

    // ---- 4. Stabilisation + mixing ------------------------------------------------
    bool throttleActive = false;
    if (armed) {
      if (thr < THROTTLE_IDLE_US) {
        // On the ground at idle: spin at minimum, no PID, no integrator wind-up.
        pidReset(pidRoll); pidReset(pidPitch); pidReset(pidYaw);
        for (int i = 0; i < 4; i++) out[i] = MOTOR_MIN_SPIN_US;
      } else {
        throttleActive = true;

        // Stick -> setpoints. pitch stick forward (+) = nose DOWN = negative pitch angle.
        const float rollSp  =  (rollS  / 500.0f) * MAX_ANGLE_DEG;
        const float pitchSp = -(pitchS / 500.0f) * MAX_ANGLE_DEG;
        const float yawRateSp = (yawS  / 500.0f) * MAX_YAW_RATE_DPS;

        // Outer loop: angle error -> desired rate.
        const float kA = g_angleKp;
        const float rollRateSp  = clampf(kA * (rollSp  - g_att.roll),  -MAX_RATE_DPS, MAX_RATE_DPS);
        const float pitchRateSp = clampf(kA * (pitchSp - g_att.pitch), -MAX_RATE_DPS, MAX_RATE_DPS);

        // Inner loop: rate PID.
        const float rollOut  = pidRate(g_rateRP,  pidRoll,  rollRateSp,  g_att.p, dt, RP_I_LIMIT_US,  RP_OUT_LIMIT_US);
        const float pitchOut = pidRate(g_rateRP,  pidPitch, pitchRateSp, g_att.q, dt, RP_I_LIMIT_US,  RP_OUT_LIMIT_US);
        const float yawOut   = pidRate(g_rateYaw, pidYaw,   yawRateSp,   g_att.r, dt, YAW_I_LIMIT_US, YAW_OUT_LIMIT_US);

        // Throttle stick -> base motor command (leaves headroom for stabilisation).
        const float frac = (float)(thr - THROTTLE_IDLE_US) / (2000.0f - THROTTLE_IDLE_US);
        const float base = MOTOR_MIN_SPIN_US + frac * ((MOTOR_MAX_US - THROTTLE_HEADROOM_US) - MOTOR_MIN_SPIN_US);

        mixerX(base, rollOut, pitchOut, yawOut, out);
      }
    } else {
      for (int i = 0; i < 4; i++) out[i] = MOTOR_DISARMED_US;
    }

    motorsApply(armed, out);   // single choke point: disarmed / DRY_RUN => 1000 us

    // ---- 5. Publish for Core 0 (logging, telemetry, console). No printing here! ----
    g_flight.armed = armed;
    g_flight.failsafe = !linkOk;
    g_flight.imuHealthy = imuHealthy;
    g_flight.throttleActive = throttleActive;
    g_flight.cmdThrottle = thr; g_flight.cmdPitch = pitchS; g_flight.cmdRoll = rollS; g_flight.cmdYaw = yawS;
    g_flight.rollDeg = g_att.roll; g_flight.pitchDeg = g_att.pitch;
    g_flight.gyroP = g_att.p; g_flight.gyroQ = g_att.q; g_flight.gyroR = g_att.r;
    for (int i = 0; i < 4; i++) g_flight.motorUs[i] = out[i];
    g_flight.armBlock = armed ? 0 : block;
    const uint32_t lu = micros() - t0;
    g_flight.loopUs = lu;
    if (lu > g_flight.loopUsMax) g_flight.loopUsMax = lu;
  }
}

// ============================================================================
//  CORE 0: TELEMETRY, LOGGING, CONSOLE
// ============================================================================
static void printGains() {
  Serial.printf("Gains: rp=%.3f ri=%.3f rd=%.4f | ap=%.2f | yp=%.3f yi=%.3f   (edit: g <name> <value>)\n",
                (float)g_rateRP.kp, (float)g_rateRP.ki, (float)g_rateRP.kd, (float)g_angleKp,
                (float)g_rateYaw.kp, (float)g_rateYaw.ki);
}

static void printHelp() {
  Serial.println(F(
    "\n=========== DRONE CONSOLE ===========\n"
    " d            toggle 5 Hz debug stream (attitude, rates, motors, battery, arm blockers)\n"
    " g            show PID gains\n"
    " g <n> <v>    set gain: rp ri rd (roll/pitch rate) | ap (angle P) | yp yi (yaw rate)\n"
    " zero         re-zero the current sensor (motors off, disarmed)\n"
    " mah0         reset the mAh counter\n"
    " help         this list\n"
    "(gain changes are RAM only - copy final values into config.h)\n"
    "====================================="));
}

static void printDebug() {
  const uint32_t nowMs = millis();
  ControlPacket cp = {}; uint32_t age = 0;
  const bool have = commsGetControl(cp, age);
  Serial.printf("%s link=%s(%lums) blk=0x%02X | roll %+6.1f pitch %+6.1f | p %+6.1f q %+6.1f r %+6.1f | thr %4d P%+4d R%+4d Y%+4d | M %4u %4u %4u %4u | %.2fV %+.2fA %.0fmAh %us%s | loop %luus(max %lu) rx=%lu lost=%lu\n",
                g_flight.armed ? "ARMED   " : "DISARMED", (have && age <= FAILSAFE_TIMEOUT_MS) ? "OK" : "LOST",
                (unsigned long)(have ? age : 0), g_flight.armBlock,
                (float)g_flight.rollDeg, (float)g_flight.pitchDeg,
                (float)g_flight.gyroP, (float)g_flight.gyroQ, (float)g_flight.gyroR,
                (int)g_flight.cmdThrottle, (int)g_flight.cmdPitch, (int)g_flight.cmdRoll, (int)g_flight.cmdYaw,
                (unsigned)g_flight.motorUs[0], (unsigned)g_flight.motorUs[1], (unsigned)g_flight.motorUs[2], (unsigned)g_flight.motorUs[3],
                (float)g_power.voltage, (float)g_power.current, (float)g_power.mahUsed, (unsigned)g_power.secondsLeft,
                g_power.lowBatt ? " LOWBATT" : "",
                (unsigned long)g_flight.loopUs, (unsigned long)g_flight.loopUsMax,
                (unsigned long)g_rxCount, (unsigned long)g_rxLost);
  (void)nowMs;
}

static void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (!line.length()) return;
  const int sp = line.indexOf(' ');
  const String cmd = (sp < 0) ? line : line.substring(0, sp);
  String arg = (sp < 0) ? "" : line.substring(sp + 1);
  arg.trim();

  if (cmd == "help" || cmd == "h" || cmd == "?") printHelp();
  else if (cmd == "d") { g_debug = !g_debug; Serial.printf("debug stream %s\n", g_debug ? "ON" : "OFF"); }
  else if (cmd == "zero") {
    if (g_flight.armed) Serial.println("refused: disarm first");
    else { g_zeroRequest = true; Serial.println("re-zeroing current sensor (~0.5 s)..."); }
  }
  else if (cmd == "mah0") { g_mahResetRequest = true; Serial.println("mAh counter reset"); }
  else if (cmd == "g") {
    char name[16] = {0}; float val = 0;
    if (arg.length() == 0) { printGains(); return; }
    if (sscanf(arg.c_str(), "%15s %f", name, &val) != 2 || val < 0 || val > 20) { Serial.println("usage: g <rp|ri|rd|ap|yp|yi> <0..20>"); return; }
    const String n = String(name);
    if      (n == "rp") g_rateRP.kp = val;
    else if (n == "ri") g_rateRP.ki = val;
    else if (n == "rd") g_rateRP.kd = val;
    else if (n == "ap") g_angleKp = val;
    else if (n == "yp") g_rateYaw.kp = val;
    else if (n == "yi") g_rateYaw.ki = val;
    else { Serial.println("unknown gain name"); return; }
    printGains();
  }
  else Serial.println("Unknown command. Type 'help'.");
}

static void ioTask(void*) {
  uint32_t lastTel = 0, lastLog = 0, lastFlush = 0, lastDbg = 0;
  bool wasArmed = false;
  String line;

  for (;;) {
    const uint32_t now = millis();

    commsServicePeer();

    // Telemetry back to the controller (~5 Hz).
    if (now - lastTel >= TELEMETRY_PERIOD_MS) {
      lastTel = now;
      TelemetryPacket t;
      t.voltage      = g_power.voltage;
      t.current      = g_power.current;
      t.watts        = g_power.watts;
      t.mahUsed      = g_power.mahUsed;
      t.secondsLeft  = g_power.secondsLeft;
      t.armed        = g_flight.armed;
      t.failsafe     = g_flight.failsafe;
      t.lowBattAlert = g_power.lowBatt;
      commsSendTelemetry(t);
    }

    // CSV logging every 100 ms.
    const bool armed = g_flight.armed;
    if (g_sdOk && (armed || !LOG_ONLY_WHEN_ARMED) && now - lastLog >= LOG_PERIOD_MS) {
      lastLog = now;
      loggerWriteRow(now, g_power.voltage, g_power.current, g_power.mahUsed,
                     g_flight.cmdThrottle, g_flight.cmdPitch, g_flight.cmdRoll, g_flight.cmdYaw);
    }
    if ((wasArmed && !armed) || now - lastFlush >= 1000) { lastFlush = now; loggerFlush(); }
    wasArmed = armed;

    // Serial console.
    while (Serial.available()) {
      const char c = Serial.read();
      if (c == '\n' || c == '\r') { if (line.length()) { handleCommand(line); line = ""; } }
      else if (line.length() < 40) line += c;
    }

    if (g_debug && now - lastDbg >= 200) { lastDbg = now; printDebug(); }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup() {
  motorsBegin();     // FIRST: ESC outputs at 1000 us so the ESCs arm safely

  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);   // never block if no USB host is attached (flying on battery)
#endif
  { const uint32_t t0 = millis(); while (!Serial && millis() - t0 < 2000) delay(10); }

  Serial.println("\n\n#### F450 FLIGHT FIRMWARE ####");
#if DRY_RUN
  Serial.println("*** DRY_RUN = 1 : MOTORS DISABLED (ESC outputs forced to 1000 us) ***");
#else
  Serial.println("*** DRY_RUN = 0 : REAL FLIGHT MODE - REMOVE PROPS FOR BENCH TESTS ***");
#endif

  g_flight.failsafe = true;
  g_flight.cmdThrottle = 1000;
  for (int i = 0; i < 4; i++) g_flight.motorUs[i] = MOTOR_DISARMED_US;

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(5);

  const bool imuFound = imuBegin();
  g_imuCalOk = imuFound && imuCalibrate(g_att);
  if (!g_imuCalOk) Serial.println("!!! IMU NOT READY - ARMING WILL BE REFUSED. Check MPU wiring, keep drone still, press RST.");

  powerBegin();

  const bool sdOk = loggerBegin();
  Serial.printf("SD card: %s\n", sdOk ? "OK (logging to " LOG_FILE_NAME ")" : "not available - logging disabled");

  const bool radioOk = commsBegin();
  Serial.printf("ESP-NOW: %s | channel %d | %s\n", radioOk ? "OK" : "FAILED", WIFI_CHANNEL,
                g_macLocked ? "controller MAC locked" : "learn mode (first controller packet is accepted)");
  Serial.printf("DRONE MAC: %s\n", WiFi.macAddress().c_str());

  printHelp();

  xTaskCreatePinnedToCore(flightTask, "flight", 6144, nullptr, 5, nullptr, 1);   // Core 1, highest priority
  xTaskCreatePinnedToCore(powerTask,  "power",  4096, nullptr, 3, nullptr, 0);   // Core 0
  xTaskCreatePinnedToCore(ioTask,     "io",     8192, nullptr, 2, nullptr, 0);   // Core 0
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));   // everything runs in the three tasks above
}

/*
 * ============================================================================
 *  DRY-RUN CHECKLIST (type `d` in the Serial Monitor, drone on USB power only)
 * ============================================================================
 *  Attitude signs (hold the drone and tilt it):
 *    - lift the NOSE up          -> pitch goes POSITIVE
 *    - lower the RIGHT side      -> roll  goes POSITIVE
 *    - rotate CLOCKWISE (top view)-> r (yaw rate) goes POSITIVE
 *    If one is wrong, flip the matching IMU_SIGN_* in config.h (ask if axes seem swapped).
 *
 *  Mixer directions (you can see them in the "M" columns once armed; needs the controller):
 *    - roll right  -> M3,M4 (left)  higher than M1,M2
 *    - nose-up cmd -> M1,M4 (front) higher than M2,M3
 *
 *  If arming is refused, the blk= value tells you why (add the bits):
 *    0x01 no link | 0x02 throttle not low | 0x04 switch must go DISARM->ARM
 *    0x08 IMU     | 0x10 battery too low  | 0x20 drone not level
 * ============================================================================
 */
