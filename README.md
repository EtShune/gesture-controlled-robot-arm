# Gesture-Controlled Mobile Manipulator (Dual-ESP32 + ESP-NOW)

Wireless dual-ESP32 teleoperation system pairing a wearable IMU/flex-sensor glove with a 4WD mecanum mobile base and 4-DOF servo robotic arm. Built for Independent Science Research (ISR) to address kinematic coupling in mobile manipulation via a C++ Modal Finite State Machine (FSM) and benchmarked against a 2-axis analog joystick baseline.

## Benchmark Results (ISR Study)

**Task:** Navigate obstacle course, grasp target bottle, and place onto elevated platform (`n = 5` trials per controller).

| Controller | Avg. Completion Time (s) | Avg. Errors / Trial (Boundary Exits + Drops) | Improvement vs. Baseline |
| :--- | :---: | :---: | :--- |
| **Modal Gesture Glove** | **79.6 s** | **0.6** | **34.1% faster** (`-41.2 s`), **82.4% fewer errors** |
| 2-Axis Analog Joystick | 120.8 s | 3.4 | Baseline |

## System Architecture

```text
[Glove ESP32 Transmitter] ── ESP-NOW (~50 Hz, 16-byte struct) ──▶ [Robot ESP32 Receiver]
  ├─ BNO055 9-DOF IMU (I2C 0x29)                                    ├─ Modal FSM (Mode 0 / Mode 1)
  ├─ Flex Sensor Divider (GPIO 34)                                  ├─ 2x TB6612FNG -> 4WD Mecanum Base
  └─ Tactile Mode Button (GPIO 15)                                  └─ PCA9685 (I2C 0x40, 6V Buck) -> Arm Servos
```

### ESP-NOW Telemetry Packet (`struct_message`)
Both `transmitter/sketch_glove.ino`, `benchmark/joystick.ino`, and `receiver/sketch_robotreciever.ino` share an identical broadcast payload (`FF:FF:FF:FF:FF:FF`) sent every `20 ms` (~50 Hz):

```cpp
typedef struct struct_message {
  float x_tilt;     // Roll (left/right tilt, deg)
  float y_tilt;     // Pitch (forward/back tilt, deg)
  int flex_value;   // Raw 12-bit ADC reading (0–4095)
  int mode_state;   // 0 = Drive Mode, 1 = Arm Mode
} struct_message;
```

### C++ Modal FSM & Control Conditioning (`receiver/sketch_robotreciever.ino`)
- **Mode 0 — Drive Mode:** Mecanum wheel mixing from normalized pitch (`vx`) and roll (`vy`) clamped to `±45°` (`fl = vx - vy`, `fr = vx + vy`, `bl = vx + vy`, `br = vx - vy`, scaled by `MAX_PWM = 200` with `DEADBAND_DRIVE = 10°`). Arm holds its last pose.
- **Mode 1 — Arm Mode:** Immediately stops drive motors and homes the arm on entry. Applies `DEADBAND_ARM = 25°` with hold-at-center behavior (no snap-back when returning hand to neutral) and `MAX_STEP_DEG = 0.3°/tick` slew-rate limiting for smooth joint actuation. Gripper closes when `flex_value < 700`.
- **Link-Loss Failsafe:** If no ESP-NOW packet arrives for `> 500 ms`, all four drive motors are halted via `stopMotors()`.

## Hardware & Pinout

### Glove Transmitter (`transmitter/sketch_glove.ino`)
| Component | Interface / GPIO | Notes |
| :--- | :--- | :--- |
| Adafruit BNO055 9-DOF IMU | I2C (`0x29`), Ext. Crystal | Pitch (`orientation.y`) & Roll (`orientation.z`) |
| Index Flex Sensor | `GPIO 34` (ADC1) | Voltage divider, raw `0–4095` |
| Tactile Mode Switch | `GPIO 15` (`INPUT_PULLUP`) | Falling-edge toggle with `50 ms` debounce |
| Calibration Status LED | `GPIO 2` | Blinks until `gyro == 3 && mag >= 2`, then solid |

### Robot Receiver (`receiver/sketch_robotreciever.ino`)
| Subsystem | Pins / Address | Specs & Power Isolation |
| :--- | :--- | :--- |
| Dual TB6612FNG Drivers | FL: `4/14/13`, FR: `26/27/25`<br>BL: `18/19/23`, BR: `16/17/32` | `STBY` tied to `3.3V`; strapping pin `GPIO 12` avoided; `MAX_PWM = 200` |
| PCA9685 16-Ch PWM Driver | I2C `0x40` (`SDA=21`, `SCL=22`, 50 Hz) | CH1 Shoulder (`118–178°`), CH2 Elbow (`75–170°`), CH3 Gripper (`30–110°`), pulses `120–600` |
| Power Isolation | 2S LiPo → Buck Converter (`6V`) | Dedicated 6V step-down rail powers PCA9685 servos separately from ESP32 logic |

### Joystick Baseline (`benchmark/joystick.ino`)
- 2-axis analog joystick on `GPIO 34` (X) and `GPIO 35` (Y) with startup center calibration and `±250` ADC deadband, mapped to `±45°` to reuse the exact receiver control pipeline.
- Pushbutton on `GPIO 27` (`INPUT_PULLUP`): short press (`< 500 ms`) toggles Drive/Arm mode; long press (`>= 500 ms`) toggles gripper state (`flex_value` emulated as `500` vs. `3000`).

## Build Progression & Hardware Photos

### Completed Mobile Manipulator (4WD Mecanum Chassis + 4-DOF Arm)
![Completed 4WD Mecanum Chassis and 4-DOF Robot Arm](media/completed-robot-arm-chassis.jpg)
*Fully integrated receiver platform with dual TB6612FNG mecanum drive, mounted 4-DOF servo manipulator, PCA9685 PWM controller, and isolated battery/buck power rails.*

### Mid-Build Chassis & Power-Electronics Wiring Prototype
![Mid-Build Chassis Electronics and Buck-Converter Wiring](media/mid-build-chassis-wiring.jpg)
*Mid-build wiring prototype prior to 4-DOF arm integration, showing the receiver ESP32, dual TB6612FNG motor drivers on the chassis breadboard, step-down buck converter rail isolation, and unmounted arm assembly during bench bring-up.*

### Wearable Gesture Glove Transmitter
![ESP32 Gesture Glove Transmitter](media/gesture-glove-transmitter.jpg)
*ESP32 transmitter mounted on glove with BNO055 IMU, index-finger flex sensor voltage divider (`GPIO 34`), mode toggle button (`GPIO 15`), and portable power pack.*

### 2-Axis Joystick Benchmark Baseline
![ESP32 2-Axis Joystick Baseline Transmitter](media/joystick-baseline-transmitter.jpg)
*ESP32 breadboard transmitter used for controlled ISR baseline trials against the modal gesture glove.*

### Research Poster & Symposium Display
![ISR Research Poster](docs/research-poster.jpg)
*Full research poster ("Development of a Novel Modal Gestural Interface for Mobile Manipulation") summarizing the kinematic coupling problem, build progression, and quantitative trial results.*

## Repository Structure

```text
gesture-controlled-robot-arm/
├── transmitter/
│   └── sketch_glove.ino            # ESP32 glove firmware (BNO055 + flex + mode toggle)
├── receiver/
│   └── sketch_robotreciever.ino    # ESP32 robot firmware (Modal FSM + TB6612FNG + PCA9685)
├── benchmark/
│   └── joystick.ino                # ESP32 2-axis joystick baseline transmitter
├── docs/
│   └── research-poster.jpg         # ISR symposium research poster
└── media/
    ├── completed-robot-arm-chassis.jpg
    ├── mid-build-chassis-wiring.jpg
    ├── gesture-glove-transmitter.jpg
    └── joystick-baseline-transmitter.jpg
```
