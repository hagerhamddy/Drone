#pragma once
/*
 * pid.h - rate PID with D-on-measurement, filtered D, and clamped integrator.
 * Gains are volatile so the serial console (Core 0) can tune them live while
 * the flight task (Core 1) reads them.
 */
#include "config.h"

struct PidGains {
  volatile float kp;
  volatile float ki;
  volatile float kd;
};

struct PidState {
  float integral = 0.0f;   // already in output units (us)
  float prevMeas = 0.0f;
  float dFilt    = 0.0f;
  bool  first    = true;
};

static inline void pidReset(PidState& s) { s = PidState(); }

// setpoint & measurement in deg/s; returns microseconds of motor differential.
static inline float pidRate(const PidGains& g, PidState& s, float setpoint, float meas,
                            float dt, float iLimit, float outLimit) {
  const float err = setpoint - meas;

  s.integral = clampf(s.integral + g.ki * err * dt, -iLimit, iLimit);

  // Derivative on measurement (no kick on setpoint changes), low-pass filtered.
  const float dRaw = s.first ? 0.0f : -(meas - s.prevMeas) / dt;
  s.first = false;
  s.prevMeas = meas;
  s.dFilt += (dt / (PID_D_LPF_TAU_S + dt)) * (dRaw - s.dFilt);

  return clampf(g.kp * err + s.integral + g.kd * s.dFilt, -outLimit, outLimit);
}
