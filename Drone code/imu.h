#pragma once
/*
 * imu.h - MPU-6050 driver + complementary filter.
 *
 * Body frame (see config.h): X forward, Y right, Z down.
 *   roll  : positive = right side down
 *   pitch : positive = nose up
 *   p,q,r : body rates in deg/s about X, Y, Z (r positive = clockwise from above)
 *
 * Only the flight task (Core 1) touches I2C after setup().
 */
#include <Wire.h>
#include "config.h"

struct ImuSample {          // body frame, bias NOT removed
  float ax, ay, az;         // g
  float gx, gy, gz;         // deg/s
};

struct Attitude {
  float roll = 0, pitch = 0;          // deg
  float p = 0, q = 0, r = 0;          // deg/s, bias removed
  float axf = 0, ayf = 0, azf = -1;   // low-passed accel (g)
};

static uint8_t g_mpuAddr = 0x68;
static float   g_gyroBias[3] = {0, 0, 0};
static float   g_rollTrim = 0, g_pitchTrim = 0;
static bool    g_imuCalOk = false;
static Attitude g_att;

static bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(g_mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool imuReadBytes(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(g_mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(g_mpuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Returns true if an MPU-6050 answered and was configured.
static bool imuBegin() {
  bool found = false;
  for (uint8_t a : {(uint8_t)0x68, (uint8_t)0x69}) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { g_mpuAddr = a; found = true; break; }
  }
  if (!found) return false;

  imuWrite(0x6B, 0x80); delay(100);   // reset
  imuWrite(0x6B, 0x01); delay(10);    // wake, clock = gyro X PLL
  imuWrite(0x19, 0x00);               // sample rate divider: 1 kHz
  imuWrite(0x1A, 0x03);               // DLPF ~42 Hz (tames prop vibration)
  imuWrite(0x1B, 0x08);               // gyro  +-500 dps  (65.5 LSB/dps)
  imuWrite(0x1C, 0x08);               // accel +-4 g      (8192 LSB/g)
  delay(100);

  uint8_t who = 0;
  imuReadBytes(0x75, &who, 1);
  Serial.printf("IMU: MPU at 0x%02X, WHO_AM_I=0x%02X\n", g_mpuAddr, who);
  return true;
}

static bool imuRead(ImuSample& s) {
  uint8_t b[14];
  if (!imuReadBytes(0x3B, b, 14)) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  if (r[0] == 0 && r[1] == 0 && r[2] == 0) return false;   // dead bus / sleeping chip

  constexpr float ACC_LSB = 8192.0f;
  constexpr float GYR_LSB = 65.5f;
  s.ax = IMU_SIGN_X * (r[0] / ACC_LSB);
  s.ay = IMU_SIGN_Y * (r[1] / ACC_LSB);
  s.az = IMU_SIGN_Z * (r[2] / ACC_LSB);
  s.gx = IMU_SIGN_X * (r[4] / GYR_LSB);
  s.gy = IMU_SIGN_Y * (r[5] / GYR_LSB);
  s.gz = IMU_SIGN_Z * (r[6] / GYR_LSB);
  return true;
}

static void attitudeUpdate(Attitude& a, const ImuSample& s, float dt) {
  a.p = s.gx - g_gyroBias[0];
  a.q = s.gy - g_gyroBias[1];
  a.r = s.gz - g_gyroBias[2];

  const float k = dt / (ACC_LPF_TAU_S + dt);
  a.axf += k * (s.ax - a.axf);
  a.ayf += k * (s.ay - a.ayf);
  a.azf += k * (s.az - a.azf);

  const float gRoll  = a.roll  + a.p * dt;    // gyro integration
  const float gPitch = a.pitch + a.q * dt;

  // Only trust the accelerometer when total acceleration is close to 1 g.
  const float mag = sqrtf(a.axf * a.axf + a.ayf * a.ayf + a.azf * a.azf);
  if (mag > 0.85f && mag < 1.15f) {
    const float accRoll  = atan2f(-a.ayf, -a.azf) * RAD2DEG - g_rollTrim;
    const float accPitch = atan2f(a.axf, sqrtf(a.ayf * a.ayf + a.azf * a.azf)) * RAD2DEG - g_pitchTrim;
    const float alpha = COMP_TAU_S / (COMP_TAU_S + dt);
    a.roll  = alpha * gRoll  + (1.0f - alpha) * accRoll;
    a.pitch = alpha * gPitch + (1.0f - alpha) * accPitch;
  } else {
    a.roll = gRoll;
    a.pitch = gPitch;
  }
}

// Gyro bias + level trim. Drone must sit still (and roughly level) during this.
static bool imuCalibrate(Attitude& a) {
  for (int attempt = 1; attempt <= 3; attempt++) {
    Serial.printf("IMU calibration %d/3: keep the drone STILL...\n", attempt);
    delay(300);

    double sg[3] = {0, 0, 0}, sg2[3] = {0, 0, 0}, sa[3] = {0, 0, 0};
    int n = 0;
    for (int i = 0; i < IMU_CAL_SAMPLES; i++) {
      ImuSample s;
      if (!imuRead(s)) { delay(2); continue; }
      sg[0] += s.gx; sg[1] += s.gy; sg[2] += s.gz;
      sg2[0] += (double)s.gx * s.gx; sg2[1] += (double)s.gy * s.gy; sg2[2] += (double)s.gz * s.gz;
      sa[0] += s.ax; sa[1] += s.ay; sa[2] += s.az;
      n++;
      delay(2);
    }
    if (n < IMU_CAL_SAMPLES * 0.8f) { Serial.println("  too many I2C read errors."); continue; }

    float gm[3], am[3];
    bool still = true;
    for (int k = 0; k < 3; k++) {
      gm[k] = sg[k] / n;
      am[k] = sa[k] / n;
      const float sd = sqrtf(fmaxf(0.0, sg2[k] / n - (double)gm[k] * gm[k]));
      if (sd > IMU_CAL_MAX_GYRO_SD_DPS) still = false;
    }
    const float mag = sqrtf(am[0] * am[0] + am[1] * am[1] + am[2] * am[2]);
    if (!still)                  { Serial.println("  drone moved - retrying."); continue; }
    if (mag < 0.9f || mag > 1.1f){ Serial.printf("  |a|=%.2f g is not ~1 g - check sensor/scale.\n", mag); continue; }

    g_gyroBias[0] = gm[0]; g_gyroBias[1] = gm[1]; g_gyroBias[2] = gm[2];

    const float r0 = atan2f(-am[1], -am[2]) * RAD2DEG;
    const float p0 = atan2f(am[0], sqrtf(am[1] * am[1] + am[2] * am[2])) * RAD2DEG;
    if (fabsf(r0) <= MAX_LEVEL_TRIM_DEG && fabsf(p0) <= MAX_LEVEL_TRIM_DEG) {
      g_rollTrim = r0; g_pitchTrim = p0;
    } else {
      g_rollTrim = 0; g_pitchTrim = 0;
      Serial.printf("  WARNING: drone not level at boot (roll %.1f, pitch %.1f). Level trim NOT applied.\n", r0, p0);
    }
    a.roll = r0 - g_rollTrim;
    a.pitch = p0 - g_pitchTrim;
    a.axf = am[0]; a.ayf = am[1]; a.azf = am[2];

    Serial.printf("IMU cal OK: gyro bias %.2f %.2f %.2f dps | level trim roll %.2f pitch %.2f deg\n",
                  g_gyroBias[0], g_gyroBias[1], g_gyroBias[2], g_rollTrim, g_pitchTrim);
    return true;
  }
  return false;
}
