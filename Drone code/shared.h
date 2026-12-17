#pragma once
/*
 * shared.h - state published by the flight task (Core 1) and read by the
 * telemetry / logging / console task (Core 0). Single 32-bit values are
 * atomic on the ESP32-S3, so volatile is sufficient here.
 */
#include <Arduino.h>

struct FlightShared {
  volatile bool     armed;
  volatile bool     failsafe;        // control link lost > FAILSAFE_TIMEOUT_MS
  volatile bool     imuHealthy;
  volatile bool     throttleActive;  // armed and stick above idle (i.e. flying)
  volatile int16_t  cmdThrottle;     // last stick values, for logging
  volatile int16_t  cmdPitch;
  volatile int16_t  cmdRoll;
  volatile int16_t  cmdYaw;
  volatile float    rollDeg, pitchDeg;
  volatile float    gyroP, gyroQ, gyroR;     // deg/s
  volatile uint16_t motorUs[4];              // commanded (even in dry run)
  volatile uint8_t  armBlock;                // bitmask: why arming is refused
  volatile uint32_t loopUs, loopUsMax;
};

static FlightShared g_flight = {};

enum : uint8_t {
  BLK_NO_LINK  = 1,    // no fresh control packets
  BLK_THROTTLE = 2,    // throttle stick not low
  BLK_SWITCH   = 4,    // arm switch has not been seen in DISARM since link/boot/disarm
  BLK_IMU      = 8,    // IMU not healthy / not calibrated
  BLK_BATT     = 16,   // battery voltage too low / not present
  BLK_TILT     = 32    // drone not level
};
