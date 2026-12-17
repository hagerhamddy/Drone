#pragma once
/*
 * power.h - Core 0: ADC1 voltage/current with moving-average filtering,
 * Coulomb counting, and the battery-time estimator (placeholder linear
 * regression blended with a Coulomb-counting baseline).
 */
#include "config.h"
#include "shared.h"

struct PowerState {
  volatile float    voltage;          // filtered pack voltage (V)
  volatile float    current;          // filtered current (A)
  volatile float    watts;
  volatile float    mahUsed;
  volatile uint16_t secondsLeft;      // estimated time to the 10.5 V cutoff
  volatile bool     lowBatt;          // <= V_LOW_ALERT for > 1 s (hysteresis to V_LOW_CLEAR)
  volatile bool     batteryPresent;   // false when running from USB only
  volatile float    flightAvgAmps;
};
static PowerState g_power = {};

static float         g_acsZeroMv = ACS_ZERO_NOMINAL_MV;
static float         g_startRemainingMah = USABLE_CAPACITY_MAH;
static volatile bool g_zeroRequest = false;
static volatile bool g_mahResetRequest = false;

template <int N>
class MovAvg {
 public:
  float add(float v) {
    if (_n == N) _sum -= _buf[_i]; else _n++;
    _buf[_i] = v;
    _sum += v;
    if (++_i >= N) {                       // exact re-sum once per wrap: no float drift
      _i = 0;
      float s = 0; for (int k = 0; k < N; k++) s += _buf[k];
      _sum = s;
    }
    return _sum / _n;
  }
  void reset() { _i = 0; _n = 0; _sum = 0; }
 private:
  float _buf[N];
  int _i = 0, _n = 0;
  float _sum = 0;
};

static float adcAvgMv(int pin, int n = 8) {
  uint32_t s = 0;
  for (int i = 0; i < n; i++) s += analogReadMilliVolts(pin);
  return s / (float)n;
}

static float readBatteryVoltsRaw() {
  return adcAvgMv(PIN_VBAT) / 1000.0f / VBAT_DIV_RATIO * VBAT_CAL;
}

static float readCurrentAmpsRaw() {
  return CURRENT_SIGN * (adcAvgMv(PIN_ISENSE) - g_acsZeroMv) / ACS_MV_PER_AMP;
}

static void zeroCurrentSensor() {
  float s = 0;
  const int N = 500;
  for (int i = 0; i < N; i++) { s += adcAvgMv(PIN_ISENSE, 4); delay(1); }
  g_acsZeroMv = s / N;
}

// Called from setup() while disarmed and motors idle.
static void powerBegin() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
  analogSetPinAttenuation(PIN_ISENSE, ADC_11db);

  zeroCurrentSensor();
  Serial.printf("Current sensor zero = %.0f mV at pin (nominal %.0f mV)%s\n", g_acsZeroMv, ACS_ZERO_NOMINAL_MV,
                (g_acsZeroMv < 1500 || g_acsZeroMv > 1850) ? "  <-- WARNING: off nominal, check ACS712 wiring" : "");

  float v = 0;
  for (int i = 0; i < 64; i++) { v += readBatteryVoltsRaw(); delay(2); }
  v /= 64.0f;
  g_power.voltage = v;
  g_power.batteryPresent = v > 6.0f;
  g_power.flightAvgAmps = TYPICAL_FLIGHT_AMPS;

  // Coulomb baseline starts from the resting voltage (state of charge estimate).
  if (g_power.batteryPresent)
    g_startRemainingMah = USABLE_CAPACITY_MAH * clampf((v - V_CUTOFF) / (V_FULL - V_CUTOFF), 0.0f, 1.0f);
  Serial.printf("Battery: %.2f V (%s), est. usable capacity at boot %.0f mAh\n", v,
                g_power.batteryPresent ? "present" : "NOT present - USB only", g_startRemainingMah);
}

// ---------------------------------------------------------------------------
//  ML placeholder: remaining mAh until 10.5 V from [Vcomp, Iavg, mAhUsed]
// ---------------------------------------------------------------------------
static inline float mlRemainingMah(float vComp, float iAvg, float mahUsed) {
  return ML_W0 + ML_W_V * vComp + ML_W_I * iAvg + ML_W_MAH * mahUsed;
}

static void powerTask(void*) {
  MovAvg<32> vAvg, iAvg;
  float mah = 0.0f, iFlight = TYPICAL_FLIGHT_AMPS, secSmooth = -1.0f;
  bool lowFlag = false;
  uint32_t lastUs = micros(), lastMlMs = 0, lowSinceMs = 0;
  TickType_t last = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));   // 100 Hz sampling
    const uint32_t nowUs = micros();
    const float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    const uint32_t nowMs = millis();

    if (g_zeroRequest && !g_flight.armed) { zeroCurrentSensor(); iAvg.reset(); g_zeroRequest = false; }
    if (g_mahResetRequest) { mah = 0.0f; g_mahResetRequest = false; }

    const float v = vAvg.add(readBatteryVoltsRaw());
    const float i = iAvg.add(readCurrentAmpsRaw());

    // Coulomb counting: mAh += I * dt / 3.6
    const float iInt = (fabsf(i) < CURRENT_DEADBAND_A) ? 0.0f : i;
    if (iInt > 0.0f) mah += iInt * 1000.0f * dt / 3600.0f;

    g_power.voltage = v;
    g_power.current = i;
    g_power.watts = v * i;
    g_power.mahUsed = mah;
    g_power.batteryPresent = v > 6.0f;

    // Low-battery alert with 1 s debounce and hysteresis.
    if (g_power.batteryPresent && v <= V_LOW_ALERT) {
      if (lowSinceMs == 0) lowSinceMs = nowMs;
      if (nowMs - lowSinceMs >= 1000) lowFlag = true;
    } else {
      lowSinceMs = 0;
      if (v >= V_LOW_CLEAR || !g_power.batteryPresent) lowFlag = false;
    }
    g_power.lowBatt = lowFlag;

    // Time-left estimate at 5 Hz.
    if (nowMs - lastMlMs >= 200) {
      lastMlMs = nowMs;

      if (g_flight.throttleActive && i > 1.0f)    // learn the real flight current
        iFlight += (i - iFlight) * (0.2f / FLIGHT_AVG_TAU_S);
      g_power.flightAvgAmps = iFlight;
      const float iEst = fmaxf(iFlight, MIN_EST_AMPS);

      // Baseline: Coulomb counting.
      const float remCb = fmaxf(0.0f, g_startRemainingMah - mah);
      float sec = remCb * 3.6f / iEst;

      // Regression, blended in when the voltage reading is plausible.
      if (g_power.batteryPresent && v < 14.0f) {
        const float vComp = v + fmaxf(i, 0.0f) * PACK_IR_OHMS;   // sag compensation
        const float remMl = fmaxf(0.0f, mlRemainingMah(vComp, iFlight, mah));
        const float secMl = remMl * 3.6f / iEst;
        sec = ML_BLEND * secMl + (1.0f - ML_BLEND) * sec;
      }

      if (secSmooth < 0.0f) secSmooth = sec; else secSmooth += 0.15f * (sec - secSmooth);
      g_power.secondsLeft = (uint16_t)clampf(secSmooth, 0.0f, (float)MAX_SECONDS_LEFT);
    }
  }
}
