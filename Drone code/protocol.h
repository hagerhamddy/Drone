#pragma once
/*
 * protocol.h - ESP-NOW packets. The controller firmware MUST use these exact
 * structs (byte for byte).
 *
 * STICK CONVENTIONS (what the drone firmware assumes):
 *   throttle : 1000 (stick down) .. 2000 (stick up)
 *   yaw      : -500..+500, positive = rotate CLOCKWISE (nose to the right)
 *   pitch    : -500..+500, positive = stick FORWARD  (nose down, fly forward)
 *   roll     : -500..+500, positive = stick RIGHT    (right side down, fly right)
 *   armSwitch: true = switch in ARM position
 */
#include <Arduino.h>

typedef struct __attribute__((packed)) {
  uint16_t throttle;      // 1000 to 2000
  int16_t yaw;            // -500 to +500
  int16_t pitch;          // -500 to +500
  int16_t roll;           // -500 to +500
  bool armSwitch;         // true = switch in ARM position, false = DISARMED
  uint32_t packetCounter; // Incrementing sequence number
} ControlPacket;

typedef struct __attribute__((packed)) {
  float voltage;          // Live 3S LiPo voltage (V)
  float current;          // Live current draw (A)
  float watts;            // Instantaneous power (W)
  float mahUsed;          // Cumulative capacity consumed (mAh)
  uint16_t secondsLeft;   // Estimated remaining flight time until 10.5V cutoff (s)
  bool armed;             // Actual drone armed state
  bool failsafe;          // true if ESP-NOW signal lost > 500 ms
  bool lowBattAlert;      // true if voltage <= 10.8V
} TelemetryPacket;

// Catch accidental changes: both boards must agree on these sizes.
static_assert(sizeof(ControlPacket) == 13, "ControlPacket size changed");
static_assert(sizeof(TelemetryPacket) == 21, "TelemetryPacket size changed");
