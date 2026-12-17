#pragma once
// ============================================================================
// protocol.h - wire format shared byte-for-byte with the drone firmware.
// Do NOT change field order, types or packing.
// ============================================================================
#include <stdint.h>

// Controller -> Drone (13 bytes)
typedef struct __attribute__((packed)) {
  uint16_t throttle;      // 1000 to 2000
  int16_t yaw;            // -500 to +500
  int16_t pitch;          // -500 to +500
  int16_t roll;           // -500 to +500
  bool armSwitch;         // true = switch in ARM position, false = DISARMED
  uint32_t packetCounter; // Incrementing sequence number
} ControlPacket;

// Drone -> Controller (21 bytes)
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

static_assert(sizeof(ControlPacket) == 13, "ControlPacket size changed");
static_assert(sizeof(TelemetryPacket) == 21, "TelemetryPacket size changed");
