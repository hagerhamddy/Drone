#pragma once
// ============================================================================
// sticks.h - ADC reading, smoothing, calibration model, mapping to the
//            ControlPacket values, arm-switch debounce and boot lock.
//
// Threading: sticksUpdate() is called ONLY by controlTask. Everything other
// tasks need is published through sticksPublish()/sticksGetSnapshot() or the
// mutex-guarded calibration table.
// ============================================================================
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "protocol.h"

// ---------------------------------------------------------------------------
// Axis identifiers and names
// ---------------------------------------------------------------------------
enum AxisId : uint8_t { AX_THR = 0, AX_YAW = 1, AX_PIT = 2, AX_ROL = 3, AX_COUNT = 4 };
static const uint8_t AXIS_PINS[AX_COUNT] = {PIN_THROTTLE, PIN_YAW, PIN_PITCH, PIN_ROLL};
static const char* const AXIS_NAMES[AX_COUNT] = {"THR", "YAW", "PIT", "ROL"};

// Per-axis calibration data
struct AxisCal {
  int32_t minV;   // raw ADC at one end of travel
  int32_t maxV;   // raw ADC at the other end
  int32_t ctr;    // raw ADC at rest/centre (unused for throttle)
  bool    inv;    // invert direction
};

// Snapshot of everything controlTask computed in its latest cycle.
struct StickSnapshot {
  int16_t raw[AX_COUNT];      // oversampled raw ADC
  int16_t smooth[AX_COUNT];   // after EMA
  int16_t mapped[AX_COUNT];   // THR 1000..2000, others -500..+500
  bool    swArm;              // debounced: switch physically in ARM position
  bool    bootLock;           // boot lock still active (forces armSwitch=false)
  ControlPacket pkt;          // the packet built this cycle
  uint32_t stamp;             // millis() when produced
};

// ---------------------------------------------------------------------------
// Shared state
// ---------------------------------------------------------------------------
static AxisCal  g_cal[AX_COUNT];                 // active calibration (guarded by g_calMux)
static bool     g_calStored = false;             // true = a valid stored calibration is in use
static portMUX_TYPE g_calMux  = portMUX_INITIALIZER_UNLOCKED;
static StickSnapshot g_snap;                     // latest snapshot (guarded by g_snapMux)
static portMUX_TYPE g_snapMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool g_calibrating = false;      // true -> controlTask pauses ADC + TX
static volatile bool g_filterReset = false;      // ask controlTask to re-seed the EMA
static volatile bool g_bootLock    = true;       // written only by controlTask

// controlTask-private state
static float    g_ema[AX_COUNT];
static bool     g_emaInit = false;
static bool     g_swInit = false, g_swDeb = false, g_swRawLast = false;
static uint32_t g_swRawSince = 0;
static bool     g_disarmTiming = false;
static uint32_t g_disarmSince = 0;

// ---------------------------------------------------------------------------
// Calibration helpers
// ---------------------------------------------------------------------------

// Fill a calibration table with the defaults from config.h.
static inline void sticksSetDefaults(AxisCal c[AX_COUNT]) {
  for (uint8_t i = 0; i < AX_COUNT; i++) {
    c[i].minV = DEF_MIN;
    c[i].maxV = DEF_MAX;
    c[i].ctr  = DEF_CTR;
    c[i].inv  = DEF_INV[i];
  }
}

// Sanity check of one axis (range >= 1000 counts, centre inside min..max).
static inline bool calAxisValid(const AxisCal& c, bool isThrottle) {
  if (c.minV < 0 || c.maxV > ADC_MAX_VAL) return false;
  if ((c.maxV - c.minV) < CAL_MIN_RANGE) return false;
  if (!isThrottle && (c.ctr < c.minV || c.ctr > c.maxV)) return false;
  return true;
}

// Install a calibration table (thread-safe).
static inline void sticksApplyCal(const AxisCal c[AX_COUNT], bool stored) {
  portENTER_CRITICAL(&g_calMux);
  for (uint8_t i = 0; i < AX_COUNT; i++) g_cal[i] = c[i];
  g_calStored = stored;
  portEXIT_CRITICAL(&g_calMux);
}

// Copy the active calibration out (thread-safe).
static inline void sticksGetCal(AxisCal c[AX_COUNT], bool* stored = nullptr) {
  portENTER_CRITICAL(&g_calMux);
  for (uint8_t i = 0; i < AX_COUNT; i++) c[i] = g_cal[i];
  if (stored) *stored = g_calStored;
  portEXIT_CRITICAL(&g_calMux);
}

// Toggle the invert flag of one axis; returns the new value.
static inline bool sticksToggleInv(uint8_t axis) {
  bool v;
  portENTER_CRITICAL(&g_calMux);
  g_cal[axis].inv = !g_cal[axis].inv;
  v = g_cal[axis].inv;
  portEXIT_CRITICAL(&g_calMux);
  g_filterReset = true;
  return v;
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------

// Configure ADC + switch pin, load defaults. Call once from setup().
static inline void sticksInit() {
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_ARM_SW, INPUT_PULLUP);
  AxisCal d[AX_COUNT];
  sticksSetDefaults(d);
  sticksApplyCal(d, false);
  memset(&g_snap, 0, sizeof(g_snap));
  g_snap.bootLock = true;
  g_bootLock = true;
}

// ---------------------------------------------------------------------------
// Reading and mapping
// ---------------------------------------------------------------------------

// Oversampled raw read of one axis (ADC1 pins only).
static inline int readAxisRaw(uint8_t axis) {
  uint32_t s = 0;
  for (uint8_t i = 0; i < ADC_OVERSAMPLE; i++) s += (uint32_t)analogRead(AXIS_PINS[axis]);
  return (int)(s / ADC_OVERSAMPLE);
}

// Throttle: fraction of calibrated travel -> 1000..2000 with end dead zones.
static inline int mapThrottle(float v, const AxisCal& c) {
  float span = (float)(c.maxV - c.minV);
  if (span < 1.0f) span = 1.0f;
  float f = (v - (float)c.minV) / span;
  if (f < 0.0f) f = 0.0f;
  if (f > 1.0f) f = 1.0f;
  if (c.inv) f = 1.0f - f;
  if (f < THR_DEAD_LOW) return THR_OUT_MIN;               // bottom 3 % -> exactly 1000
  if (f > 1.0f - THR_DEAD_HIGH) return THR_OUT_MAX;       // top 2 % -> exactly 2000
  float g = (f - THR_DEAD_LOW) / (1.0f - THR_DEAD_HIGH - THR_DEAD_LOW);
  int out = THR_OUT_MIN + (int)lroundf(g * (float)(THR_OUT_MAX - THR_OUT_MIN));
  if (out < THR_OUT_MIN) out = THR_OUT_MIN;
  if (out > THR_OUT_MAX) out = THR_OUT_MAX;
  return out;
}

// Yaw/pitch/roll: asymmetric linear map around the calibrated centre,
// deadband, optional expo, inversion by negation -> -500..+500.
static inline int mapCentered(float v, const AxisCal& c) {
  float d  = v - (float)c.ctr;
  float ad = fabsf(d);
  if (ad <= (float)CENTER_DEADBAND) return 0;
  float span = (d < 0.0f) ? (float)(c.ctr - c.minV) : (float)(c.maxV - c.ctr);
  float usable = span - (float)CENTER_DEADBAND;
  if (usable < 1.0f) usable = 1.0f;
  float n = (ad - (float)CENTER_DEADBAND) / usable;
  if (n > 1.0f) n = 1.0f;
  if (EXPO > 0.0f) n = (1.0f - EXPO) * n + EXPO * n * n * n;   // optional expo
  int out = (int)lroundf(n * (float)AXIS_OUT_MAX);
  if (d < 0.0f) out = -out;
  if (c.inv) out = -out;
  if (out >  AXIS_OUT_MAX) out =  AXIS_OUT_MAX;
  if (out < -AXIS_OUT_MAX) out = -AXIS_OUT_MAX;
  return out;
}

// ---------------------------------------------------------------------------
// controlTask-only: one full sample + packet build
// ---------------------------------------------------------------------------

// Reads all axes + switch, updates the boot lock and fills 's' (the
// packetCounter field is left 0; the caller sets it).
static inline void sticksUpdate(uint32_t now, StickSnapshot& s) {
  AxisCal c[AX_COUNT];
  sticksGetCal(c);

  if (g_filterReset) { g_emaInit = false; g_filterReset = false; }

  for (uint8_t a = 0; a < AX_COUNT; a++) {
    int raw = readAxisRaw(a);
    if (!g_emaInit) g_ema[a] = (float)raw;
    else            g_ema[a] += EMA_ALPHA * ((float)raw - g_ema[a]);
    s.raw[a]    = (int16_t)raw;
    s.smooth[a] = (int16_t)lroundf(g_ema[a]);
    s.mapped[a] = (int16_t)((a == AX_THR) ? mapThrottle(g_ema[a], c[a])
                                          : mapCentered(g_ema[a], c[a]));
  }
  g_emaInit = true;

  // ---- arm switch: LOW = ARM, debounced 30 ms ----
  bool rawSw = (digitalRead(PIN_ARM_SW) == LOW);
  if (!g_swInit) {
    g_swInit = true; g_swRawLast = rawSw; g_swRawSince = now; g_swDeb = rawSw;
  } else {
    if (rawSw != g_swRawLast) { g_swRawLast = rawSw; g_swRawSince = now; }
    else if (rawSw != g_swDeb && (uint32_t)(now - g_swRawSince) >= SW_DEBOUNCE_MS) g_swDeb = rawSw;
  }

  // ---- boot lock: release only after DISARMED seen for BOOT_LOCK_MS ----
  if (g_bootLock) {
    if (!g_swDeb) {
      if (!g_disarmTiming) { g_disarmTiming = true; g_disarmSince = now; }
      if ((uint32_t)(now - g_disarmSince) >= BOOT_LOCK_MS) g_bootLock = false;
    } else {
      g_disarmTiming = false;
    }
  }

  s.swArm    = g_swDeb;
  s.bootLock = g_bootLock;
  s.stamp    = now;

  // ---- packet (sign conventions: see section 4) ----
  s.pkt.throttle      = (uint16_t)s.mapped[AX_THR];
  s.pkt.yaw           = (int16_t)s.mapped[AX_YAW];
  s.pkt.pitch         = (int16_t)s.mapped[AX_PIT];
  s.pkt.roll          = (int16_t)s.mapped[AX_ROL];
  s.pkt.armSwitch     = (!g_bootLock) && g_swDeb;   // boot lock forces false
  s.pkt.packetCounter = 0;
}

// Publish a snapshot for other tasks (display, serial console).
static inline void sticksPublish(const StickSnapshot& s) {
  portENTER_CRITICAL(&g_snapMux);
  g_snap = s;
  portEXIT_CRITICAL(&g_snapMux);
}

// Copy of the latest published snapshot.
static inline StickSnapshot sticksGetSnapshot() {
  StickSnapshot s;
  portENTER_CRITICAL(&g_snapMux);
  s = g_snap;
  portEXIT_CRITICAL(&g_snapMux);
  return s;
}

// ---------------------------------------------------------------------------
// Blocking serial calibration (called from the console task only, while
// g_calibrating == true so controlTask is paused).
// Returns true and fills res[] if the result is valid.
// ---------------------------------------------------------------------------
static inline bool sticksCalibrate(AxisCal res[AX_COUNT]) {
  AxisCal cur[AX_COUNT];
  sticksGetCal(cur);

  Serial.println(F("STEP 1: release ALL sticks, throttle fully DOWN"));
  for (int s = CAL_COUNTDOWN_S; s > 0; s--) {
    Serial.printf("  %d...\n", s);
    delay(1000);
  }
  Serial.println(F("  sampling rest position..."));
  uint32_t sum[AX_COUNT] = {0, 0, 0, 0};
  for (uint16_t n = 0; n < CAL_REST_SAMPLES; n++) {
    for (uint8_t a = 0; a < AX_COUNT; a++) sum[a] += (uint32_t)readAxisRaw(a);
    delay(3);
  }
  int32_t rest[AX_COUNT], mn[AX_COUNT], mx[AX_COUNT];
  for (uint8_t a = 0; a < AX_COUNT; a++) {
    rest[a] = (int32_t)(sum[a] / CAL_REST_SAMPLES);
    mn[a] = rest[a];
    mx[a] = rest[a];
  }

  Serial.printf("STEP 2: move EVERY stick through its FULL range for %d s\n", CAL_MOVE_S);
  uint32_t t0 = millis();
  int lastShown = -1;
  while ((uint32_t)(millis() - t0) < (uint32_t)CAL_MOVE_S * 1000UL) {
    for (uint8_t a = 0; a < AX_COUNT; a++) {
      int32_t v = readAxisRaw(a);
      if (v < mn[a]) mn[a] = v;
      if (v > mx[a]) mx[a] = v;
    }
    int left = (int)CAL_MOVE_S - (int)((millis() - t0) / 1000UL);
    if (left != lastShown) { Serial.printf("  %d s left\n", left); lastShown = left; }
    delay(5);
  }

  bool ok = true;
  for (uint8_t a = 0; a < AX_COUNT; a++) {
    res[a].minV = mn[a];
    res[a].maxV = mx[a];
    res[a].ctr  = rest[a];
    if (a == AX_THR) res[a].inv = (rest[a] > (mn[a] + mx[a]) / 2);  // rest position -> 1000
    else             res[a].inv = cur[a].inv;                        // keep user's direction fix
    if ((mx[a] - mn[a]) < CAL_WARN_RANGE)
      Serial.printf("WARNING: %s range only %ld counts (stick barely moved)\n", AXIS_NAMES[a], (long)(mx[a] - mn[a]));
    if (!calAxisValid(res[a], a == AX_THR)) {
      Serial.printf("ERROR: %s calibration invalid (range<%ld or centre outside min..max)\n", AXIS_NAMES[a], (long)CAL_MIN_RANGE);
      ok = false;
    }
  }
  return ok;
}
