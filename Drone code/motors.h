#pragma once
/*
 * motors.h - ESC PWM (ESP32 Arduino Core 3.x LEDC API) + X-frame mixer.
 *
 *   M1 Front-Right (GPIO4) CCW     M4 Front-Left (GPIO7) CW
 *   M2 Rear-Right  (GPIO5) CW      M3 Rear-Left  (GPIO6) CCW
 *
 * Mixer sign convention (matches imu.h / pid output):
 *   roll  > 0 : right side down  -> left motors (M3,M4) speed up
 *   pitch > 0 : nose up          -> front motors (M1,M4) speed up
 *   yaw   > 0 : clockwise        -> CCW motors (M1,M3) speed up (their reaction
 *                                   torque turns the frame clockwise)
 */
#include "config.h"

static inline void motorWriteUsRaw(uint8_t idx, uint16_t us) {
  if (us < 1000) us = 1000;            // hard clamp: never leave the ESC pulse range
  if (us > 2000) us = 2000;
  const uint32_t periodUs = 1000000UL / ESC_PWM_HZ;
  const uint32_t maxDuty  = (1UL << ESC_PWM_BITS) - 1;
  ledcWrite(PIN_ESC[idx], ((uint32_t)us * maxDuty + periodUs / 2) / periodUs);
}

// Call FIRST in setup(): the ESCs need a valid 1000 us signal as soon as they power up.
static void motorsBegin() {
  for (int i = 0; i < 4; i++) ledcAttach(PIN_ESC[i], ESC_PWM_HZ, ESC_PWM_BITS);
  for (int i = 0; i < 4; i++) motorWriteUsRaw(i, MOTOR_DISARMED_US);
}

// THE ONLY place motor outputs are written in flight. Disarmed or DRY_RUN => 1000 us.
static void motorsApply(bool armed, const uint16_t us[4]) {
  for (int i = 0; i < 4; i++) {
    uint16_t v = MOTOR_DISARMED_US;
#if !DRY_RUN
    if (armed) v = us[i];
#else
    (void)armed; (void)us;
#endif
    motorWriteUsRaw(i, v);
  }
}

static void mixerX(float base, float roll, float pitch, float yaw, uint16_t out[4]) {
  float m[4] = {
    base - roll + pitch + yaw,   // M1 FR  CCW
    base - roll - pitch - yaw,   // M2 RR  CW
    base + roll - pitch + yaw,   // M3 RL  CCW
    base + roll + pitch - yaw    // M4 FL  CW
  };

  // If the top motor exceeds the maximum, shift all down to keep the differential.
  float mx = m[0];
  for (int i = 1; i < 4; i++) if (m[i] > mx) mx = m[i];
  if (mx > MOTOR_MAX_US) {
    const float over = mx - MOTOR_MAX_US;
    for (int i = 0; i < 4; i++) m[i] -= over;
  }

  for (int i = 0; i < 4; i++) {
    m[i] = clampf(m[i] + MOTOR_TRIM_US[i], (float)MOTOR_MIN_SPIN_US, (float)MOTOR_MAX_US);
    out[i] = (uint16_t)(m[i] + 0.5f);
  }
}
