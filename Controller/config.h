#pragma once
// ============================================================================
// config.h - every tunable constant of the controller lives here.
// ============================================================================
#include <Arduino.h>

// Core 3.x only. If the macro is undefined the preprocessor evaluates it as 0,
// so this also catches very old cores.
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "This firmware requires ESP32 Arduino Core 3.x (not 2.x)"
#endif

// ---------------------------------------------------------------------------
// Pins (section 2 - do not change, do not add)
// ---------------------------------------------------------------------------
constexpr uint8_t PIN_THROTTLE = 32;  // left stick  VRy (ADC1)
constexpr uint8_t PIN_YAW      = 33;  // left stick  VRx (ADC1)
constexpr uint8_t PIN_PITCH    = 34;  // right stick VRy (ADC1, input-only)
constexpr uint8_t PIN_ROLL     = 35;  // right stick VRx (ADC1, input-only)
constexpr uint8_t PIN_ARM_SW   = 25;  // SPDT toggle, INPUT_PULLUP, LOW = ARM
constexpr uint8_t PIN_SDA      = 21;  // OLED SDA
constexpr uint8_t PIN_SCL      = 22;  // OLED SCL

// ---------------------------------------------------------------------------
// Serial
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;

// ---------------------------------------------------------------------------
// Radio
// ---------------------------------------------------------------------------
constexpr uint8_t  WIFI_CHANNEL      = 1;     // must equal the drone's channel
constexpr uint32_t RADIO_RETRY_MS    = 2000;  // retry period when init/add_peer fails
constexpr uint32_t TELEM_STALE_MS    = 1000;  // telemetry older than this = stale
constexpr uint16_t ACK_FAIL_LIMIT    = 10;    // consecutive failures before "NO ACK"
// Default drone MAC (from esptool). Can be overridden from NVS / serial console.
#define DRONE_MAC_INIT {0x68, 0xEE, 0x8F, 0x4C, 0xF8, 0x7C}
static const uint8_t DRONE_MAC_DEFAULT[6] = DRONE_MAC_INIT;

// ---------------------------------------------------------------------------
// Control loop
// ---------------------------------------------------------------------------
constexpr uint32_t CONTROL_RATE_HZ = 50;      // 1..100 (drone failsafes at 500 ms)
static_assert(CONTROL_RATE_HZ >= 1 && CONTROL_RATE_HZ <= 100, "CONTROL_RATE_HZ must be 1..100");
constexpr uint32_t CONTROL_PERIOD_MS = 1000 / CONTROL_RATE_HZ;
constexpr uint32_t DISPLAY_PERIOD_MS = 100;   // 10 Hz OLED refresh

// ---------------------------------------------------------------------------
// ADC / stick processing
// ---------------------------------------------------------------------------
constexpr int      ADC_MAX_VAL     = 4095;
constexpr uint8_t  ADC_OVERSAMPLE  = 8;       // reads averaged per axis per cycle
constexpr float    EMA_ALPHA       = 0.35f;   // smoothing at 50 Hz

// Calibration defaults (used until a valid calibration exists)
constexpr int32_t  DEF_MIN = 0;
constexpr int32_t  DEF_MAX = 4095;
constexpr int32_t  DEF_CTR = 2048;
// Per-axis default invert flags: THR, YAW, PIT, ROL (fix with the "inv" command)
constexpr bool     DEF_INV[4] = {false, false, false, false};

constexpr int32_t  CAL_MIN_RANGE   = 1000;    // below this a calibration is rejected
constexpr int32_t  CAL_WARN_RANGE  = 1500;    // below this: "stick barely moved"
constexpr uint8_t  CAL_COUNTDOWN_S = 3;
constexpr uint16_t CAL_REST_SAMPLES = 200;
constexpr uint8_t  CAL_MOVE_S      = 8;

// Throttle mapping
constexpr float    THR_DEAD_LOW    = 0.03f;   // below -> exactly 1000
constexpr float    THR_DEAD_HIGH   = 0.02f;   // above (1-0.02) -> exactly 2000
constexpr int      THR_OUT_MIN     = 1000;
constexpr int      THR_OUT_MAX     = 2000;
// Centered axes (yaw/pitch/roll)
constexpr int      CENTER_DEADBAND = 15;      // +-15 ADC counts (about 3 % of full range)
constexpr int      AXIS_OUT_MAX    = 500;     // output is -500..+500
constexpr float    EXPO            = 0.0f;    // 0 = linear (OFF). 0..1 softens centre.

// ---------------------------------------------------------------------------
// Arm switch / safety
// ---------------------------------------------------------------------------
constexpr uint32_t SW_DEBOUNCE_MS    = 30;    // switch must be stable this long
constexpr uint32_t BOOT_LOCK_MS      = 300;   // DISARMED must be seen this long to release lock
constexpr uint16_t THROTTLE_ARM_LIMIT = 1050; // drone refuses to arm above this (hint only)
constexpr uint32_t ARM_REFUSE_MS     = 1500;  // switch ARM but drone not armed this long -> hint

// ---------------------------------------------------------------------------
// OLED
// ---------------------------------------------------------------------------
constexpr uint8_t  OLED_W      = 128;
constexpr uint8_t  OLED_H      = 64;
constexpr uint8_t  OLED_ADDR   = 0x3C;
constexpr uint32_t I2C_FREQ    = 400000;
constexpr uint32_t BOOT_SCREEN_MS = 2500;

// ---------------------------------------------------------------------------
// Storage / console
// ---------------------------------------------------------------------------
#define NVS_NAMESPACE "ctrl"
constexpr uint32_t RESET_CONFIRM_MS = 10000;  // "reset" must be followed by "reset yes" within this
