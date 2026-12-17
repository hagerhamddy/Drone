#pragma once
/*
 * config.h - every pin, limit and tuning constant in ONE place.
 */
#include <Arduino.h>

// ============================================================================
//  SAFETY MODE
// ============================================================================
//  1 = DRY RUN : ESC outputs are FORCED to 1000 us no matter what (motors can
//                never spin) and the battery arm-check is bypassed so you can
//                test attitude + mixer logic on USB power alone.
//  0 = REAL FLIGHT : motors are driven. Only set this after the dry-run checks.
#define DRY_RUN 0

// ============================================================================
//  PINS (do not change)
// ============================================================================
constexpr uint8_t PIN_ESC[4] = {4, 5, 6, 7};   // M1 FR(CCW)  M2 RR(CW)  M3 RL(CCW)  M4 FL(CW)
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 9;
constexpr int PIN_SD_CS   = 10;
constexpr int PIN_SD_MOSI = 11;
constexpr int PIN_SD_SCK  = 12;
constexpr int PIN_SD_MISO = 13;
constexpr int PIN_ISENSE  = 1;    // ACS712 via 1k/2k divider
constexpr int PIN_VBAT    = 2;    // battery via 10k/3.3k divider

// ============================================================================
//  ESC / MOTORS
// ============================================================================
// 400 Hz lets the ESCs take a new command every 2.5 ms (50 Hz = 20 ms is far too
// slow to stabilise a quad). Verify your ESCs accept 400 Hz on the bench first.
constexpr uint32_t ESC_PWM_HZ   = 400;
constexpr uint8_t  ESC_PWM_BITS = 12;

constexpr uint16_t MOTOR_DISARMED_US = 1000;
constexpr uint16_t MOTOR_MIN_SPIN_US = 1200;   // bench: motor 4 needs 1200 us to spin smoothly
constexpr uint16_t MOTOR_MAX_US      = 2000;
constexpr float    MOTOR_TRIM_US[4]  = {0.0f, 0.0f, 0.0f, 0.0f};   // per-motor offsets if needed

constexpr uint16_t THROTTLE_IDLE_US    = 1050;   // stick below this = "grounded": motors idle, PID off
constexpr uint16_t ARM_MAX_THROTTLE_US = 1050;   // must be at/below this to arm
constexpr float    THROTTLE_HEADROOM_US = 100.0f; // top of throttle range left free for stabilisation

// ============================================================================
//  FLIGHT LOOP / SAFETY
// ============================================================================
constexpr uint32_t LOOP_PERIOD_MS       = 2;      // 500 Hz
constexpr uint32_t FAILSAFE_TIMEOUT_MS  = 500;    // no packet this long -> disarm
constexpr uint8_t  IMU_FAIL_LIMIT       = 10;     // consecutive failed reads -> disarm
constexpr float    ARM_MAX_TILT_DEG     = 15.0f;
constexpr float    MIN_ARM_VOLTAGE_V    = 11.0f;
constexpr bool     CRASH_DISARM         = true;
constexpr float    CRASH_ANGLE_DEG      = 70.0f;

// ============================================================================
//  CONTROL LIMITS (stick -> setpoints)
// ============================================================================
constexpr float MAX_ANGLE_DEG     = 30.0f;    // full stick roll/pitch
constexpr float MAX_YAW_RATE_DPS  = 120.0f;   // full stick yaw
constexpr float MAX_RATE_DPS      = 200.0f;   // limit of the angle loop's rate demand
constexpr int   STICK_DEADBAND    = 8;        // of +-500

// ============================================================================
//  PID GAINS  (CONSERVATIVE, UNTUNED STARTING POINTS - tune on a tether!)
//  Outputs are in microseconds of motor differential.
// ============================================================================
constexpr float ANGLE_KP     = 4.5f;     // (deg/s) per degree of angle error
constexpr float RATE_RP_KP   = 0.8f;     // us per (deg/s)
constexpr float RATE_RP_KI   = 1.5f;
constexpr float RATE_RP_KD   = 0.015f;
constexpr float RATE_YAW_KP  = 1.5f;
constexpr float RATE_YAW_KI  = 0.8f;

constexpr float RP_OUT_LIMIT_US  = 350.0f;
constexpr float RP_I_LIMIT_US    = 120.0f;
constexpr float YAW_OUT_LIMIT_US = 250.0f;
constexpr float YAW_I_LIMIT_US   = 100.0f;
constexpr float PID_D_LPF_TAU_S  = 0.0053f;   // ~30 Hz low-pass on the D term

// ============================================================================
//  IMU
// ============================================================================
// Body frame used everywhere: X forward, Y right, Z down.
// MPU mounted flat, component side UP, its X arrow pointing to the FRONT:
//   chip X = forward, chip Y = LEFT, chip Z = UP
//   => body x = +cx, y = -cy, z = -cz
// If the dry run shows a wrong sign, flip the matching constant here.
constexpr int IMU_SIGN_X = +1;
constexpr int IMU_SIGN_Y = -1;
constexpr int IMU_SIGN_Z = -1;

constexpr float COMP_TAU_S      = 0.5f;    // complementary filter time constant
constexpr float ACC_LPF_TAU_S   = 0.01f;   // accel low-pass (~16 Hz)
constexpr int   IMU_CAL_SAMPLES = 600;
constexpr float IMU_CAL_MAX_GYRO_SD_DPS = 1.5f;
constexpr float MAX_LEVEL_TRIM_DEG = 10.0f;
constexpr float RAD2DEG = 57.29578f;

// ============================================================================
//  POWER SENSING
// ============================================================================
constexpr float VBAT_DIV_RATIO = 3.3f / (10.0f + 3.3f);          // 0.24812
constexpr float VBAT_CAL       = 1.0f;                           // trim vs multimeter
constexpr float ACS_DIV_RATIO  = 2.0f / (1.0f + 2.0f);           // 0.66667
constexpr float ACS_MV_PER_AMP = 66.0f * ACS_DIV_RATIO;          // 44 mV/A after divider
constexpr float ACS_ZERO_NOMINAL_MV = 2500.0f * ACS_DIV_RATIO;   // ~1667 mV
constexpr float CURRENT_SIGN   = 1.0f;                           // set -1 if current reads negative
constexpr float CURRENT_DEADBAND_A = 0.10f;

// ============================================================================
//  BATTERY MODEL / ML
// ============================================================================
constexpr float PACK_CAPACITY_MAH   = 2200.0f;
constexpr float USABLE_FRACTION     = 0.85f;
constexpr float USABLE_CAPACITY_MAH = PACK_CAPACITY_MAH * USABLE_FRACTION;
constexpr float V_FULL      = 12.6f;
constexpr float V_CUTOFF    = 10.5f;
constexpr float V_LOW_ALERT = 10.8f;     // lowBattAlert when <= this (1 s debounce)
constexpr float V_LOW_CLEAR = 11.0f;
constexpr float PACK_IR_OHMS = 0.045f;   // pack resistance guess for sag compensation
constexpr float TYPICAL_FLIGHT_AMPS = 14.0f;   // prior for time-left before first flight
constexpr float MIN_EST_AMPS        = 2.0f;
constexpr float FLIGHT_AVG_TAU_S    = 20.0f;

// Placeholder linear regression: remaining_mAh = W0 + WV*Vcomp + WI*Iavg + WMAH*mAhUsed
// Replace with coefficients trained offline from flight_log.csv, then raise ML_BLEND to ~1.0.
constexpr float ML_BLEND  = 0.5f;        // 0 = Coulomb counting only, 1 = ML only
constexpr float ML_W_V    = USABLE_CAPACITY_MAH / (V_FULL - V_CUTOFF);
constexpr float ML_W0     = -ML_W_V * V_CUTOFF;
constexpr float ML_W_I    = -15.0f;
constexpr float ML_W_MAH  = 0.0f;
constexpr uint16_t MAX_SECONDS_LEFT = 5999;   // 99:59 on the controller OLED

// ============================================================================
//  TELEMETRY / LOGGING
// ============================================================================
constexpr uint32_t TELEMETRY_PERIOD_MS = 200;    // 5 Hz
constexpr uint32_t LOG_PERIOD_MS       = 100;    // 10 Hz
constexpr bool     LOG_ONLY_WHEN_ARMED = true;
constexpr uint32_t SD_SPI_HZ           = 4000000;
#define LOG_FILE_NAME "/flight_log.csv"

// ============================================================================
//  Small helpers
// ============================================================================
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int   clampi(int v, int lo, int hi)       { return v < lo ? lo : (v > hi ? hi : v); }
static inline int   deadbandI(int v, int db)            { return (v > -db && v < db) ? 0 : v; }
