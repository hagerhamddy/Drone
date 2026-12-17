# DIY ESP32 Quadcopter with Onboard Battery-Time Prediction

A custom-built **450 mm X-frame quadcopter** and **handheld ground controller**, both built on ESP32 microcontrollers. There is no off-the-shelf flight controller (Betaflight, Pixhawk, etc.): stabilization, radio link, power monitoring, data logging and flight-time prediction are all written from scratch in C++ for the Arduino-ESP32 core and FreeRTOS.

> ⚠️ **Safety first.** This is an experimental flight controller with **untuned PID gains**. Always bench-test with `DRY_RUN = 1`, remove the propellers for motor tests, and do the first flights on a tether in a safe open area.

---

## Table of Contents

- [Features](#features)
- [System Architecture](#system-architecture)
- [Hardware](#hardware)
- [Wiring / Pinout](#wiring--pinout)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [First-Time Bring-Up Procedure](#first-time-bring-up-procedure)
- [Serial Consoles](#serial-consoles)
- [Safety Systems](#safety-systems)
- [Radio Protocol](#radio-protocol)
- [Battery-Time Prediction & Logging](#battery-time-prediction--logging)
- [Project Status & Roadmap](#project-status--roadmap)
- [License](#license)

---

## Features

- **Custom 500 Hz flight loop**: MPU-6050 sensor fusion (complementary filter) with cascaded Angle-P / Rate-PID control and X-frame motor mixing.
- **Dual-core design**: flight control is pinned to Core 1, so slow SD-card writes and radio work on Core 0 never delay motor updates.
- **Bidirectional ESP-NOW link** (2.4 GHz, no router): 50 Hz pilot commands up, 5 Hz telemetry down.
- **Handheld controller** with dual analog joysticks, arm switch, NVS-stored stick calibration, and a 128×64 OLED showing live telemetry.
- **Onboard power monitoring**: pack voltage, current, power (W) and consumed capacity (mAh via Coulomb counting).
- **Flight-time prediction**: remaining seconds until the 10.5 V cutoff, from a regression model blended with a Coulomb-counting baseline.
- **Flight data logging** to a FAT32 MicroSD card (`/flight_log.csv`, 10 Hz) for offline ML training.
- **Multiple safety interlocks**: 6-bit arming gate, link-loss failsafe, IMU-fault and crash-angle disarm, and a `DRY_RUN` mode that makes motors physically unable to spin.
- **Runtime tuning** over a serial console (PID gains, current-sensor zeroing, stick calibration).

## System Architecture

```
 HANDHELD CONTROLLER (ESP32-WROOM-32U)                 QUADCOPTER (ESP32-S3)
 ┌────────────────────────────────────┐   ControlPacket   ┌─────────────────────────────────┐
 │ Core 1 @ 50 Hz : sticks + switch   │ ────────────────► │ Core 0 : ESP-NOW rx, powerTask  │
 │ Core 0 @ 10 Hz : OLED display      │   13 B @ 50 Hz    │          (100 Hz), ioTask       │
 │                                    │                   │          (logging, telemetry)   │
 │                                    │ ◄──────────────── │ Core 1 : flightTask @ 500 Hz    │
 └────────────────────────────────────┘  TelemetryPacket  │   IMU → filter → PID → mixer    │
                                           21 B @ 5 Hz     │   → 4× ESC PWM                  │
                                                           └─────────────────────────────────┘
```

| Task | Board / Core | Rate | Responsibility |
|---|---|---|---|
| `flightTask` | Drone / Core 1 (prio 5) | 500 Hz | IMU read, attitude estimate, PID, mixing, ESC output, arming & failsafe |
| `powerTask` | Drone / Core 0 (prio 3) | 100 Hz | ADC sampling, Coulomb counting, time-left estimate |
| `ioTask` | Drone / Core 0 (prio 2) | ~5 ms | Telemetry TX, SD logging, serial console |
| `controlTask` | Controller / Core 1 | 50 Hz | Read & filter sticks, arm switch, send `ControlPacket` |
| `displayTask` | Controller / Core 0 | 10 Hz | OLED rendering |

## Hardware

### Aircraft

| Part | Model |
|---|---|
| Frame | F450 (450 mm, integrated PDB) |
| Flight computer | ESP32-S3-DevKitC-1U |
| IMU | MPU-6050 (GY-521), I²C `0x68` |
| Motors | 4 × A2212 1000KV BLDC |
| ESCs | 4 × 30 A (BEC red wires disconnected) |
| Propellers | 1045 (10 × 4.5"), 2 CW + 2 CCW |
| Battery | 3S 11.1 V 2200 mAh LiPo |
| Current sensor | ACS712 30 A (+ 1 kΩ / 2 kΩ divider) |
| Voltage sense | 10 kΩ / 3.3 kΩ divider |
| Logger | MicroSD SPI module (FAT32) |
| Regulation | 5 V buck converter + 1000 µF and 0.1 µF decoupling capacitors |

Power is split into two isolated domains: the high-current propulsion domain (11.1–12.6 V straight from the PDB to the ESCs) and a clean 5 V avionics domain from a dedicated buck converter.

### Ground Controller

| Part | Model |
|---|---|
| MCU | 30-pin ESP32-WROOM-32U (USB-C) |
| Sticks | 2 × dual-axis analog joysticks |
| Arm switch | MTS-102 SPDT toggle |
| Display | 0.96" SSD1306 OLED, 128×64, I²C `0x3C` |

## Wiring / Pinout

### Drone (ESP32-S3)

| GPIO | Connection |
|---|---|
| 1 | ACS712 current sense (via 1k/2k divider) |
| 2 | Battery voltage (via 10k/3.3k divider) |
| 4 / 5 / 6 / 7 | ESC 1 FR (CCW) / ESC 2 RR (CW) / ESC 3 RL (CCW) / ESC 4 FL (CW) |
| 8 / 9 | MPU-6050 SDA / SCL |
| 10 / 11 / 12 / 13 | SD card CS / MOSI / SCK / MISO |

Do not use GPIO 19/20 (native USB) or 35–37 (PSRAM).

### Controller (ESP32-WROOM-32U)

| GPIO | Connection |
|---|---|
| 32 | Left stick VRy: Throttle |
| 33 | Left stick VRx: Yaw |
| 34 | Right stick VRy: Pitch |
| 35 | Right stick VRx: Roll |
| 25 | Arm switch (`INPUT_PULLUP`, LOW = ARMED) |
| 21 / 22 | OLED SDA / SCL |

All analog inputs use **ADC1** only, because ADC2 is unusable while Wi-Fi/ESP-NOW is active.

## Repository Structure

Arduino requires the sketch folder name to match the `.ino` file name:

```
.
├── drone_flight/                # Aircraft firmware (ESP32-S3)
│   ├── drone_flight.ino         # setup(), flight task, arming logic, serial console
│   ├── config.h                 # all pins, limits, PID gains, battery/ML constants
│   ├── protocol.h               # ControlPacket / TelemetryPacket (shared with controller)
│   ├── shared.h                 # thread-safe state shared between cores
│   ├── pid.h                    # PID implementation
│   ├── imu.h                    # MPU-6050 driver, calibration, complementary filter
│   ├── motors.h                 # LEDC PWM output and the motorsApply() choke point
│   ├── power.h                  # voltage/current sensing, Coulomb counting, time-left estimator
│   ├── comms.h                  # ESP-NOW receive/transmit, peer learning
│   └── logger.h                 # SD card CSV logger
│
├── controller_flight/           # Handheld controller firmware (ESP32-WROOM-32U)
│   ├── controller_flight.ino    # setup(), control task, serial console
│   ├── config.h                 # pins, rates, calibration and safety constants
│   ├── protocol.h               # same packet definitions as the drone
│   ├── sticks.h                 # ADC oversampling, EMA filter, calibration, mapping
│   ├── storage.h                # NVS (Preferences) calibration storage
│   ├── comms.h                  # ESP-NOW link
│   └── display.h                # OLED UI
│
└── docs/                        # Technical document, hardware monitoring doc, presentation
```

## Getting Started

### Requirements

- **Arduino IDE 2.3.x**
- **ESP32 Arduino Core 3.x** (the controller firmware refuses to compile on 2.x)
- No extra libraries for the drone. The controller needs **Adafruit SSD1306** and **Adafruit GFX** (install from the Library Manager).

### 1. Flash the drone

1. Open `drone_flight/drone_flight.ino`.
2. Board: **ESP32S3 Dev Module**, **USB CDC On Boot: Enabled** (native USB port), **PSRAM: Disabled**.
3. In `config.h`, set `#define DRY_RUN 1` for the first flash.
4. Upload, then open the Serial Monitor at **115200** baud.

### 2. Flash the controller

1. Open `controller_flight/controller_flight.ino`.
2. Board: **ESP32 Dev Module** (30-pin WROOM-32U).
3. Upload and open the Serial Monitor at **115200** baud.

### 3. Pair the boards

The controller sends to a stored drone MAC address, and the drone learns the controller's MAC from its first valid packet.

1. On the drone, read its MAC from the boot log (`esptool` or Serial output).
2. On the controller, run `info` and check the stored drone MAC. If it differs from yours, set it with `dronemac <AA:BB:CC:DD:EE:FF>`. The default in `config.h` is `DRONE_MAC_INIT`, which you **must change** to your own board's MAC.
3. Both boards use **Wi-Fi channel 1**.

## First-Time Bring-Up Procedure

Follow this order. Do not skip steps.

1. **Controller calibration**: with the arm switch in DISARMED, run `cal` and move each stick through its full range. Run `joy` to confirm directions (Throttle up = 2000, Yaw right = +500, Pitch forward = +500, Roll right = +500). Fix any reversed axis with `inv thr|yaw|pit|rol`.
2. **Dry run** (`DRY_RUN = 1`, USB power only, motors cannot spin): on the drone type `d` for the debug stream. Tilt the airframe by hand and confirm attitude signs. If a sign is wrong, flip `IMU_SIGN_X/Y/Z` in `config.h`.
3. **Link and arming tests**: verify OLED telemetry, each arming blocker, and the 500 ms link-loss failsafe.
4. **Current sensor**: with the drone disarmed, run `zero` to re-zero the ACS712 (expected midpoint is about 1600–1670 mV on GPIO 1).
5. **Props off, `DRY_RUN = 0`**: check motor numbering and spin directions.
6. **Tethered hover**: tune gains live with `g` (see below), then copy the final values into `config.h`.

## Serial Consoles

### Drone (115200 baud)

| Command | Action |
|---|---|
| `d` | Toggle the 5 Hz debug stream (attitude, rates, motors, battery, arm blockers) |
| `g` | Show PID gains |
| `g <rp\|ri\|rd\|ap\|yp\|yi> <value>` | Set a gain at runtime (RAM only, copy final values into `config.h`) |
| `zero` | Re-zero the current sensor (disarmed only) |
| `mah0` | Reset the mAh counter |
| `help` | List commands |

### Controller (115200 baud)

| Command | Action |
|---|---|
| `help` | List commands |
| `mac` | Print this board's MAC |
| `info` | Show stored calibration, drone MAC and settings |
| `joy` | Live stick stream (to verify directions) |
| `cal` | Run stick calibration |
| `inv thr\|yaw\|pit\|rol` | Invert an axis |
| `dronemac <MAC>` | Set the drone's MAC |
| `debug` | Toggle debug output |
| `reset` then `reset yes` | Clear saved calibration (needs confirmation within 10 s) |

## Safety Systems

**Arming gate**: the drone arms only when all six conditions pass (`armBlock == 0x00`):

| Bit | Condition |
|---|---|
| `0x01` | Fresh radio link (≤ 500 ms old) |
| `0x02` | Throttle ≤ 1050 µs |
| `0x04` | Arm switch was previously seen DISARMED |
| `0x08` | IMU healthy and calibrated |
| `0x10` | Battery ≥ 11.0 V (bypassed in `DRY_RUN`) |
| `0x20` | Tilt within ±15° |

**Automatic disarm** (motors forced to 1000 µs) on: arm switch off, link lost > 500 ms, repeated IMU read failures, or tilt > 70°.

**Single choke point**: every motor command passes through `motorsApply()`, which outputs 1000 µs whenever disarmed or in `DRY_RUN`.

**Controller boot lock**: the controller ignores an ARMED switch at power-up until it has seen DISARMED continuously for 300 ms.

**Battery alerts**: low-battery flag at ≤ 10.8 V for more than 1 s (clears at 11.0 V); prediction target is the 10.5 V (3.5 V/cell) cutoff.

## Radio Protocol

ESP-NOW, `WIFI_STA`, channel 1, modem sleep disabled, **unencrypted**. Both structs are packed and size-checked with `static_assert`.

```cpp
// Controller -> Drone @ 50 Hz (13 bytes)
typedef struct __attribute__((packed)) {
  uint16_t throttle;      // 1000..2000
  int16_t  yaw;           // -500..+500
  int16_t  pitch;         // -500..+500
  int16_t  roll;          // -500..+500
  bool     armSwitch;     // true = ARMED
  uint32_t packetCounter; // sequence number for loss tracking
} ControlPacket;

// Drone -> Controller @ 5 Hz (21 bytes)
typedef struct __attribute__((packed)) {
  float    voltage;       // V
  float    current;       // A
  float    watts;         // W
  float    mahUsed;       // mAh consumed
  uint16_t secondsLeft;   // predicted seconds to 10.5 V cutoff
  bool     armed;
  bool     failsafe;      // link lost > 500 ms
  bool     lowBattAlert;  // <= 10.8 V for > 1 s
} TelemetryPacket;
```

## Battery-Time Prediction & Logging

`powerTask` samples voltage and current at 100 Hz (moving-average filtered), integrates consumed capacity, and updates the time-left estimate at 5 Hz:

1. **Coulomb-counting baseline**: remaining mAh = starting capacity estimate − mAh used, divided by the learned average flight current.
2. **Linear regression**: `remaining_mAh = W0 + W_V·V_comp + W_I·I_avg + W_mAh·mAh_used`, where `V_comp` is the voltage compensated for sag (`V + I · R_pack`).
3. The two are blended with `ML_BLEND` (0 = Coulomb only, 1 = ML only) and smoothed.

> **Current state:** the regression coefficients in `config.h` are **placeholders** derived from a simple voltage/capacity line, with `ML_BLEND = 0.5`. The plan is to replace them with coefficients trained offline from real discharge logs and raise `ML_BLEND` toward 1.0.

### Logging

While armed, the drone writes `/flight_log.csv` at 10 Hz (flushed every second and on disarm):

```
timestamp_ms,voltage,current_amps,mah_used,throttle,pitch,roll,yaw
```

### Offline training workflow

1. Fly or bench-run full discharges (12.6 V → 10.5 V) and collect `flight_log.csv`.
2. On a PC (Python), compute the true remaining time per row and fit/benchmark regression models against the Coulomb-counting baseline.
3. Paste the resulting coefficients (`ML_W0`, `ML_W_V`, `ML_W_I`, `ML_W_MAH`) into `config.h` and re-flash.

## Project Status & Roadmap

**Done**
- [x] Hardware assembled and wired, dual-domain power distribution
- [x] Drone and controller firmware written (modular, dual-core)
- [x] ESP-NOW link with MAC pairing, 6-bit arming interlock and failsafes
- [x] Controller stick calibration (NVS) and OLED telemetry
- [x] SD logging and Coulomb-counting + placeholder regression estimator

**To do**
- [ ] Complete `DRY_RUN` bench verification (arming blockers, failsafe, IMU signs)
- [ ] Props-off motor spin and direction verification
- [ ] Tethered hover and PID tuning (current gains are conservative starting points; consider sensor fusion for the PID input and whether the angle/rate cascade needs refinement)
- [ ] Outdoor RSSI / range test (both boards use onboard PCB antennas)
- [ ] Collect full-discharge logs and train the Python regression model
- [ ] Decide max-throttle headroom vs. the ACS712's ±30 A range (full-throttle bursts can exceed it)
- [ ] Mechanically secure breadboard/jumper connections before flight

## License

No license has been chosen yet. Add a `LICENSE` file (e.g. MIT) before publishing.

---

*Built with ESP32 Arduino Core 3.x and FreeRTOS.*
