# Hexapod Stabilizer

**A self-levelling Stewart platform on a four-wheel skid-steer vehicle.**

<p align="center">
  <em>The car tilts. The camera doesn’t.</em>
</p>

<p align="center">
  <a href="#-overview">Overview</a> •
  <a href="#-key-results">Key Results</a> •
  <a href="#-hardware">Hardware</a> •
  <a href="#-how-it-works">How It Works</a> •
  <a href="#-build-and-flash">Build & Flash</a> •
  <a href="#-team">Team</a>
</p>

<p align="center">
  <a href="Intro%20to%20Mecha%20Project%20Report.pdf"><b>📄 Read the Project Report</b></a>
</p>

> Intro to Mechatronics · Fall 2026 · College of Engineering · Mechanical Engineering Department  
> Abu Dhabi University · Instructor: Dr. Claudio Vignola

---

## 🚀 Overview

Desert-Car combines a **six-actuator Stewart platform** with a **Bluetooth-controlled wheel platform**. An MPU6050 measures the vehicle’s attitude, and one ESP32 calculates and drives the actuators to keep the upper platform level. A second ESP32 provides independent, latched-stop, skid-steer vehicle control.

The system is intended for applications such as camera stabilization, survey payloads, solar-farm inspection carts, antenna mounts, and mobile laboratory equipment.

> **Two independent control systems, one 12 V vehicle:** a platform controller and a vehicle controller share power only—not control logic—so a controller fault does not command the other system.

## 📊 Key Results

| Metric | Result |
|:---|---:|
| Pitch correction | ≈ ±20° |
| Roll correction | ≈ ±23° |
| Residual tilt | ≈ 2° or less |
| 10° tilt fully corrected | 2.2 s (simulated) |
| Actuator speed | 14 mm/s |
| Actuator stroke | 305 mm |
| Current per actuator | ≈ 1 A (measured) |
| Continuous runtime estimate | ≈ 3 h |

## 🧭 Project at a Glance

| Platform controller | Vehicle controller |
|---|---|
| MPU6050 attitude estimation | Bluetooth LE control |
| Complementary pitch/roll filter | Adafruit Bluefruit Connect app |
| 3° target steps with hysteresis | Skid steering and curves |
| Closed dead-band actuator servo | Acceleration/deceleration ramps |
| Automatic homing and level calibration | 350 ms signal timeout |
| 2 s task watchdog | 1 s motor-task watchdog |

## 🧰 Hardware

| Component | Quantity | Purpose |
|---|---:|---|
| PA-14P-12-150 linear actuators | 6 | Stewart-platform legs |
| ESP32 DevKit, 30-pin | 2 | Platform and vehicle control |
| BTS7960 / IBT-2 motor drivers | 8 | 6 actuators + 2 wheel sides |
| MPU6050 IMU | 1 | Pitch and roll measurement |
| 12 V DC wheel motors | 4 | Independent skid steering |
| 12 V, 22 Ah lead-acid battery | 1 | Actuator and wheel power |
| USB power bank | 1 | ESP32 logic power |
| 20 A main fuse and DC isolator | 1 each | Main protection |
| 5 A blade fuses | 6 | Per-actuator protection |

### Platform geometry

The three actuator pairs form the rear, front-right, and front-left corners:

| Corner | Actuator pair |
|---|---|
| Rear | 1 + 2 |
| Front-right | 3 + 4 |
| Front-left | 5 + 6 |

## 🔌 Wiring

### Platform actuator outputs

| Actuator | UP / LPWM | DOWN / RPWM |
|---:|---:|---:|
| 1 | D33 | D32 |
| 2 | D5 | D18 |
| 3 | D25 | D26 |
| 4 | D27 | D14 |
| 5 | D2 | D15 |
| 6 | D19 | D21 |

All actuator drivers share enable pin **D4**. D4 remains LOW during boot and STOP conditions.

### MPU6050

| MPU6050 | ESP32 |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | D22 |
| SCL | D23 |
| AD0 | GND — address 0x68 |

Mount it flat on the vehicle base, chip face up, with −Y toward the front and +X toward the left.

### Vehicle motor drivers

| Side | Enable | Forward | Reverse |
|---|---:|---:|---:|
| Left | D4 | D19 | D18 |
| Right | D27 | D25 | D26 |

> ⚠️ The README wiring table should be rechecked against the vehicle firmware before live installation.

### Power architecture

```text
Battery (+) ── 20 A fuse ── DC switch ── distribution block
                                          ├── 6 × 5 A actuator-fuse branches
                                          └── 12 V vehicle motor supply
Battery (−) ─────────────────────────────── common motor/logic ground

USB power bank ── 2 × ESP32 boards
ESP32 logic grounds ── BTS7960 ground terminals
ESP32 3.3 V ── BTS7960 VCC pins
```

## ⚙️ How It Works

### Platform stabilizer

1. **Boot safely:** all actuator drivers are off by default.
2. **Mount and calibrate:** the MPU6050 settles and stores the power-up position as level.
3. **Homing:** legs drive down to estimated zero, then rise to the 75 mm home position.
4. **Estimate attitude:** a complementary filter combines gyroscope and accelerometer data at 250 Hz.
5. **Quantize tilt:** 3° steps with 0.4° hysteresis prevent actuator flicker.
6. **Calculate corner heights:** corner positions are transformed using a 200 mm/rad correction gain.
7. **Drive the actuators:** a 2.5 mm start threshold and 1 mm stop threshold form an on/off dead band.

The actuator positions are currently estimated from run time because the potentiometers are not yet connected.

### Vehicle controller

The ESP32 advertises as **`HEXAPOD-CAR`** and accepts controls from **Adafruit Bluefruit Connect** using the Control Pad interface.

| Control | Action |
|---|---|
| Up / Down | Forward / reverse |
| Left / Right | Spin in place |
| Up + Left / Right | Curve while moving |
| 1 / 2 / 3 | 40% / 70% / 100% speed |
| 4 | Latched STOP until 1, 2, or 3 is pressed |

## 🛡️ Safety & Reliability

- Drivers start disabled and stop on watchdog or main-loop failure.
- Platform watchdog resets the controller after a 2 s stall.
- Vehicle motor-task watchdog operates with a 1 s timeout.
- Each actuator pair rests after 60 s of accumulated motion.
- Sensor data older than 250 ms is considered stale.
- Three IMU failures trigger I²C bus cleanup and reconnection.
- The platform refuses to move when the MPU mounting orientation is invalid.
- Bluetooth commands expire after 350 ms and the wheels ramp to a stop.
- Motor duty is ramped to prevent abrupt acceleration and reverse shock.
- The estimated position is reset after successful homing; large accumulated travel triggers a re-homing reminder.

## 🧪 Tested Results

- Six actuator drivers and all actuators operate successfully on the bench.
- Approximately 1 A was measured per actuator.
- One 5 A supply powered all six actuators together during bench testing.
- One 6 A supply powered all four wheel motors together.
- The platform firmware homes, rises to 75 mm, and stabilizes automatically.
- The vehicle firmware drives, spins, and curves successfully with an iPhone.
- Homing plus rise to 75 mm: **15.0 s + 5.3 s** in simulation.
- A 10° tilt is fully corrected in **2.2 s** in simulation.
- First leg movement after a 5° tilt: **0.20 s** with 3° steps vs **0.36 s** with smooth following.

Simulation uses stand-in Arduino libraries with models for the vehicle, MPU6050, actuators, and geometry.

## ⚠️ Current Limitations

- The platform is open-loop: the final upper-plate angle is not measured.
- Leg positions drift because they are estimated from runtime rather than potentiometers.
- Small-angle geometry is used instead of full measured inverse kinematics.
- Actuator speed and duty limits prevent compensation of fast vibration.
- Fast vibration and vehicle yaw are not corrected.
- The vehicle motor drivers do not have individual fuses.
- The car wiring table in this README is marked as requiring verification.

## 🔧 Build & Flash

### Requirements

- Arduino IDE
- ESP32 Arduino board package
- ESP32 DevKit boards
- USB power bank and appropriate USB cables
- 12 V battery and properly rated wiring/protection
- Bluefruit Connect app for vehicle control

### Platform ESP32

1. Open `firmware/platform/platform_stabilizer.ino`.
2. Select the correct ESP32 DevKit board and port.
3. Upload the sketch.
4. Open Serial Monitor at **115200 baud**.
5. Keep the vehicle still and level for power-up calibration.

### Vehicle ESP32

1. Open `firmware/vehicle/vehicle_controller.ino`.
2. Select the correct ESP32 DevKit board and port.
3. Upload the sketch.
4. Connect to BLE device **`HEXAPOD-CAR`** using Bluefruit Connect.
5. Use the Control Pad interface.

### Recommended startup sequence

1. Set the platform and vehicle hardware to a safe state.
2. Power the USB power bank first.
3. Turn on the 12 V battery main switch.
4. Keep the platform base still and level during MPU calibration.
5. Confirm the motor and actuator directions before placing the vehicle on the ground.

Turn off the system in reverse order.

## ⌨️ Serial Bench Commands

### Platform

| Key | Action |
|---|---|
| `g` | Start/re-run the homing sequence |
| `f` | Start with a full 25 s down run |
| `s` or Space | STOP |
| `+` / `-` | Adjust correction strength |
| `z` | Record the current position as level |
| `p` / `r` | Flip pitch / roll direction |
| `?` | Print help |

### Vehicle

| Key | Action |
|---|---|
| `w` / `s` | Forward / reverse |
| `a` / `d` | Curve left / right |
| `q` / `e` | Spin left / right |
| `1` / `2` | Left / right side only |
| `x` or Space | Latch STOP |
| `g` | Release STOP |
| `?` | Print help |

> **Bench-test rule:** keep all wheels off the ground until direction, wiring, and software limits are verified.

## 📁 Repository Structure

```text
Desert-Car/
├── README.md
├── INDEX.md
├── Intro to Mecha Project Report.pdf
├── firmware/
│   ├── platform/
│   │   └── platform_stabilizer.ino
│   └── vehicle/
│       └── vehicle_controller.ino
└── docs/
    ├── images/
    └── poster.pdf
```

## 🚀 Future Improvements

1. Add actuator potentiometers and an ADS1115 for true position feedback.
2. Add a second MPU6050 on the upper platform for closed-loop leveling.
3. Measure joint positions and implement full Stewart-platform inverse kinematics.
4. Add a camera gimbal for vibration beyond actuator bandwidth.
5. Add individual fuses to both vehicle motor-driver branches.
6. Add CAD, wiring diagrams, test data, and photographs to the repository.

## 👥 Team

| Name | Student ID |
|---|---:|
| Mohammed Ali El Fateh | 1095706 |
| Abdulla Massad | 1093999 |
| Mohammed Farhan | 1088454 |
| Hamad Mohammad Al Kaabi | 1093913 |

Supervised by **Dr. Claudio Vignola**.

## 📚 References

1. D. Stewart, “A platform with six degrees of freedom,” *Proc. Inst. Mech. Eng.*, 180(1), 371–386, 1965.
2. B. Dasgupta and T. Mruthyunjaya, “The Stewart platform manipulator: a review,” *Mechanism and Machine Theory*, 35(1), 15–40, 2000.
3. Mahony, Hamel, and Pflimlin, “Nonlinear complementary filters on SO(3),” *IEEE TAC*, 53(5), 1203–1218, 2008.
4. Progressive Automations, *PA-14P Feedback Linear Actuator Data Sheet*.
5. InvenSense, *MPU-6000 and MPU-6050 Product Specification*, Rev. 3.4.
6. Infineon, *BTS 7960 High Current PN Half Bridge Data Sheet*.
7. Adafruit, *Bluefruit LE Connect for iOS and Android*.

## 📜 License

A license has not yet been selected. Add a `LICENSE` file before reuse or redistribution of the project code and documentation.
