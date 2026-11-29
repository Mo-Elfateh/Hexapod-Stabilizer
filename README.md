# Hexapod Stabilizer

**A self-levelling Stewart platform on a four-wheel skid-steer vehicle.**
*The car tilts. The camera doesn't.*

Intro to Mechatronics, Fall 2026 · College of Engineering, Mechanical Engineering Department, Abu Dhabi University
Instructor: Dr. Claudio Vignola

![Final prototype](docs/images/final-prototype.jpg)

---

## Overview

When a vehicle drives over a slope, everything mounted on it tilts too, so cameras film crooked horizons and sensors measure at the wrong angle. This project keeps an upper platform level while the vehicle below it moves.

An MPU6050 inertial sensor measures the vehicle's pitch and roll. An ESP32 turns those angles into target heights for three corners of the top plate, and six linear actuators (a Stewart / hexapod platform) tilt the plate the opposite way so it stays level. A second, independent ESP32 drives the vehicle over Bluetooth from a phone.

**Possible uses:** survey and mapping cameras, solar-farm inspection carts, antenna masts, hospital and lab carts.

## Key Specifications

| Metric | Value |
|---|---|
| Pitch / roll fully corrected | about ±20° / ±23° |
| Residual tilt | about 2° or less |
| Time until first leg moves (simulated) | 0.13–0.33 s |
| 10° tilt fully corrected (simulated) | 2.2 s |
| Actuator speed | 14 mm/s (305 mm stroke) |
| Current per actuator (measured) | about 1 A |
| Estimated runtime | about 3 h continuous (about 1.5 h using half the battery) |

## What It Does and Doesn't Correct

- **Yes:** ramps and slopes up to about 20°, rolling ground, walking-pace driving
- **No:** fast vibration (a small camera gimbal would be needed), turning (yaw), or tilts above 25°

## Hardware

| Component | Qty | Notes |
|---|---|---|
| Linear actuators, Progressive Automations PA-14P-12-150 | 6 | 12 V DC, 667 N, 305 mm stroke, about 14 mm/s, 25% duty cycle |
| ESP32 DevKit (30-pin) | 2 | One for the platform, one for the vehicle |
| BTS7960 (IBT-2) motor drivers | 8 | 6 for actuators, 2 for wheel sides |
| MPU6050 IMU | 1 | Accelerometer + gyroscope, I²C |
| 12 V DC wheel motors | 4 | Two per side |
| 12 V 22 Ah lead-acid battery | 1 | Powers actuators and wheel motors |
| USB power bank | 1 | Powers both ESP32 boards |
| 20 A main fuse, DC main switch | 1 each | Main protection and isolation |
| 5 A blade fuses | 6 | One per actuator driver |
| Steel vehicle frame, triangular base and top plates | 1 each | U-joints at the base, 1/4" rod ends on top |

![CAD model](docs/images/cad-model.png)

### Platform geometry

The six actuators work as three pairs, one pair per corner of the top plate:

| Corner | Actuators |
|---|---|
| Rear | 1 + 2 |
| Front-right | 3 + 4 |
| Front-left | 5 + 6 |

## Wiring

### Platform ESP32 (actuators)

| Actuator | UP (LPWM) | DOWN (RPWM) |
|---|---|---|
| 1 | D33 | D32 |
| 2 | D5 | D18 |
| 3 | D25 | D26 |
| 4 | D27 | D14 |
| 5 | D2 | D15 |
| 6 | D19 | D21 |

All six drivers share one enable pin, **D4**. When D4 is LOW, every driver is off.

### MPU6050

| MPU6050 | ESP32 |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | D22 |
| SCL | D23 |
| AD0 | GND (I²C address 0x68) |

The sensor is mounted flat on the vehicle base, chip facing up, with the −Y axis pointing to the front and +X to the left.

### Vehicle ESP32 (wheels)

<!-- TODO: verify against firmware/vehicle before publishing. The report's table and the code disagree on which side uses which pins. -->

| Side | Enable | Forward | Reverse |
|---|---|---|---|
| Left | D4 | D19 | D18 |
| Right | D27 | D25 | D26 |

### Power

```
Battery (+) → 20 A main fuse → DC main switch → distribution block
            → 6× 5 A fuses → actuator BTS7960 B+
            → car BTS7960 B+ (direct)
Battery (−) → distribution block (−) → all BTS7960 B−
```

Both ESP32 boards run from the USB power bank, with their grounds tied to the motor-driver ground. The two ESP32 logic supplies feed the BTS7960 VCC pins at 3.3 V.

![Power and signal paths](docs/images/power-signal-paths.png)
![Organized wiring](docs/images/wiring-overview.jpg)

## How It Works

The system is two independent programs that share only the 12 V battery, so a fault in one does not move the other.

### Platform controller

![Platform flowchart](docs/images/platform-flowchart.png)

1. **Start-up and homing.** Drivers start off. The MPU6050 is calibrated (450 readings, about 2 s) and the power-up tilt is stored as "level". After a 3 s pause, all legs run down to their limit switches to find position zero, then rise to the 75 mm home height. The actuator potentiometers are not connected, so leg positions are estimated from run time.
2. **Tilt estimation.** The MPU6050 is read at 250 Hz. A complementary filter (τ = 0.2 s) blends the gyroscope (fast, but drifts) with the accelerometer (stable, but noisy). Accelerometer correction is applied only when total acceleration is between 0.8 g and 1.2 g, followed by 0.1 s smoothing.
3. **3° steps.** Tilt is rounded to the nearest 3° with 0.4° hysteresis. Tilts under about 1.9° count as level, noise cannot make the target flicker, and each new step gives one clear movement.
4. **Corner heights.** For each corner *k*:

   `h_k = h_home − (x_k·θ + y_k·φ) · R_P`

   with `h_home = 75 mm` and `R_P = 200 mm/rad`. Corner positions (x forward, y left) are rear (−1, 0), front-right (0.5, −0.866) and front-left (0.5, 0.866). If any corner would move more than 70 mm, all three corrections are scaled down together. Above 25° total tilt the platform holds position until the tilt drops below 23°.
5. **Actuator drive.** Each pair is driven like an on/off servo with a dead band: it starts when the error exceeds 2.5 mm and stops below 1 mm. The actuators run at full speed because PWM was not reliable on this hardware.

**Worked example:** with the front raised 9°, the rear corner moves to 75 + 0.157 × 200 ≈ 106 mm (up 31 mm) and both front corners move to about 59 mm (down 16 mm), so the plate tilts back by the same angle.

### Vehicle controller

![Car flowchart](docs/images/car-flowchart.png)

The car ESP32 advertises as a Bluetooth LE device named `HEXAPOD-CAR` and works with the **Adafruit Bluefruit Connect** app (Control Pad).

| Button | Action |
|---|---|
| Up / Down | Drive forward / reverse |
| Left or Right alone | Spin on the spot |
| Up + Left or Right | Curve while moving |
| 1 / 2 / 3 | Speed 40 / 70 / 100% (also releases STOP) |
| 4 | STOP (latched until 1, 2 or 3 is pressed) |

Steering is skid steering: the two sides get different speeds or opposite directions. Wheel PWM is 5 kHz at 10-bit resolution, with acceleration and deceleration ramps and a 150 ms pause when reversing.

## Safety Features

| Feature | Behaviour |
|---|---|
| Drivers off by default | D4 is LOW at boot, while waiting, and after a stop |
| Watchdog (platform) | If the main loop stalls for 2 s, drivers are cut and the ESP32 restarts |
| Duty-cycle guard | A leg pair rests after 60 s of running (about 25% duty cycle) |
| Sensor monitoring | Readings older than 250 ms are not trusted; after 3 failed reads the I²C bus is cleared and reconnected |
| Mounting check | The legs never move if the sensor orientation settings are invalid |
| Re-homing reminder | Suggested after about 3 m of total leg travel |
| Car signal loss | Commands expire after 350 ms, then the car ramps to a stop |
| Car watchdog | 1 s watchdog on the motor task |

## Design Calculations

- **Load per leg:** `F ≈ m·g / (6 sin α)`. For 4.5 kg at α = 60° this is about 8.5 N, only 1.3% of the 667 N rating, so actuator speed and duty cycle limit the design, not force.
- **Correction range:** with 70 mm of travel either side of home, the rear corner can fully correct about `70 / (1 × 200) = 0.35 rad ≈ 20°` of pitch, and the front corners about `70 / (0.866 × 200) = 0.40 rad ≈ 23°` of roll.
- **Battery life:** `t ≈ C / I_avg ≈ 22 Ah / 7.5 A ≈ 3 h` (actuators limited to 25% duty plus about 6 A for the wheels). This is an upper estimate.

## Results

| Test | Result | Source |
|---|---|---|
| Six actuators and drivers | All working | Bench |
| Current per actuator | About 1 A | Measured |
| All six actuators together | Ran from a 5 A supply | Bench |
| All four wheel motors together | Ran from a 6 A supply | Bench |
| Platform program | Homes, rises to 75 mm and levels automatically from the power bank | Prototype |
| Vehicle program | Drives, spins and curves from an iPhone | Prototype |
| Homing, then rise to 75 mm | 15.0 s + 5.3 s | Simulation |
| 10° tilt fully corrected | 2.2 s | Simulation |
| First leg moves after a 5° tilt | 0.20 s (3° steps) vs 0.36 s (smooth following) | Simulation |

Simulation figures come from compiling the firmware against stand-in Arduino libraries and running it against a physics model of the vehicle, the MPU6050 and the actuators.

## Limitations

- **Open loop:** the sensor is on the vehicle, not the top plate, so nothing measures the final plate angle.
- **Estimated leg positions:** computed from run time, so they drift with load and battery voltage and need periodic re-homing.
- **Small-angle geometry:** full inverse kinematics would need measured joint positions.
- **Speed and duty cycle:** at 14 mm/s with a 25% duty cycle, the platform cannot compensate fast disturbances or run continuously on rough ground.
- **Electrical protection:** the two vehicle motor drivers have no individual fuses and rely on the 20 A main fuse.

## Problems We Solved

| Problem | Fix |
|---|---|
| Actuators moved opposite to the command | UP mapped to LPWM and DOWN to RPWM |
| Slow, creeping platform response | 3° steps with hysteresis, 0.1 s smoothing, 2.5 mm dead band |
| Vehicle turned very slowly | Opposite-side spin and a faster ramp while turning |
| Drivers seemed dead on the bench | Bench supply current limit raised (0.5 A was below motor start-up current) |
| Actuators unreliable with PWM | Plain on/off drive |
| MPU6050 gave no data | The chip starts asleep; firmware now wakes and configures it |

## Future Improvements

1. Read the actuators' built-in potentiometers (through an ADS1115 ADC over I²C) for real position feedback.
2. Add a second MPU6050 on the top plate for closed-loop control.
3. Measure joint positions and implement full inverse kinematics.
4. Add a small camera gimbal for vibration the slow actuators cannot handle.
5. Add fuses for the two vehicle motor drivers.

## Repository Structure

```
.
├── README.md
├── firmware/
│   ├── platform/platform_stabilizer.ino
│   └── vehicle/vehicle_controller.ino
└── docs/
    ├── images/
    └── poster.pdf
```

## Build and Flash

1. Install the Arduino IDE with the **ESP32 board package**.
2. Open `firmware/platform/platform_stabilizer.ino`, select your ESP32 DevKit board, and upload it to the platform ESP32. Open the Serial Monitor at **115200 baud** (optional) to see status lines and use the single-key commands.
3. Open `firmware/vehicle/vehicle_controller.ino` and upload it to the vehicle ESP32.
4. Power on the USB power bank first, then the 12 V main switch. Power off in reverse order.
5. Keep the vehicle **still and on level ground at power-up**, because that tilt is stored as "level".
6. On your phone, open **Bluefruit Connect**, connect to `HEXAPOD-CAR`, and use the Control Pad.

## Team

| Name | Student ID |
|---|---|
| Mohammed Farhan | 1088454 |
| Abdulla Massad | 1093999 |
| Mohammad Ali El Fateh | 1095706 |
| Hamad Mohammad Al Kaabi | 1093913 |

Supervised by Dr. Claudio Vignola.

## Poster

![Project poster](docs/images/poster.png)

## References

1. D. Stewart, "A platform with six degrees of freedom," *Proc. Inst. Mech. Eng.*, vol. 180, no. 1, pp. 371–386, 1965.
2. B. Dasgupta and T. S. Mruthyunjaya, "The Stewart platform manipulator: a review," *Mech. Mach. Theory*, vol. 35, no. 1, pp. 15–40, 2000.
3. R. Mahony, T. Hamel, and J.-M. Pflimlin, "Nonlinear complementary filters on the special orthogonal group," *IEEE Trans. Autom. Control*, vol. 53, no. 5, pp. 1203–1218, 2008.
4. Progressive Automations, *PA-14P Feedback Linear Actuator Data Sheet*.
5. InvenSense, *MPU-6000 and MPU-6050 Product Specification*, Rev. 3.4, 2013.
6. Infineon, *BTS 7960 High Current PN Half Bridge Data Sheet*.
7. Adafruit, *Bluefruit LE Connect for iOS and Android*, Adafruit Learning System.

## License

<!-- TODO: choose a license (for example MIT for code) and add a LICENSE file. -->
