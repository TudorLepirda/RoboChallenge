# Karkinos-14 — Autonomous Humanoid Biped (RoboChallenge 2026)
<img width="768" height="1024" alt="robot_hero" src="https://github.com/user-attachments/assets/fe05475f-2d62-4d8b-98a8-a50a5a803db3" />

Autonomous ESP32 firmware for a **14-DOF humanoid combat biped** (adapted from the Karkinos SS 3D-printed chassis, removing the two wrist/hand servos) built for **RoboChallenge 2026**.

## Highlights

- **Instant Power-On Start**: Boots straight into battle stance, runs a fast ~200 ms IMU gyro-bias calibration, and enters autonomous combat immediately when the main power switch is flipped (configurable `START_DELAY_MS` in [platformio.ini](platformio.ini) if the 5-second competition rule is required).
- **14 Direct ESP32 Servos**: Hardware LEDC PWM (`ESP32Servo`) powered through a dedicated step-down BEC, with minimum-jerk quintic trajectory interpolation ($s(u) = 10u^3 - 15u^4 + 6u^5$) at a deterministic **50 Hz** loop — zero blocking `delay()` calls during combat.
- **1-Meter Virtual Ring Geofence**: 2D dead-reckoning odometry fused with IMU yaw heading tracks $(x, y, \theta)$ inside a `1.0 m` diameter ring (`0.50 m` radius, `0.42 m` hard safety limit). Predictive boundary checks block outward lunges and automatically pivot + return to the ring center before exiting.
- **Closed-Loop PD Balance & Fall Recovery**: Complementary-filtered MPU6050 attitude drives real-time pitch/roll compensation on the ankles and hips, lowers the CoM into `CROUCH_GUARD` when pushed hard, and automatically executes `RECOVER_PRONE`, `RECOVER_SUPINE`, or `RECOVER_ROLL_SIDE` get-up sequences when knocked down.
- **Combat Repertoire**: Left jab, right cross, 1-2 punch combo, two-handed sumo push, lateral dodge strafes, radar sweep search, and 2-link analytical planar leg IK helpers.

<img width="768" height="1024" alt="build_frame_assembly" src="https://github.com/user-attachments/assets/dbd9308e-1798-4c2a-925f-53378829213e" />

## Hardware & Pinout

| Subsystem | Component | ESP32 Pins |
| :--- | :--- | :--- |
| **Right Leg (4)** | Ankle Roll, Knee Pitch, Hip Pitch, Hip Roll | `13, 14, 27, 26` |
| **Left Leg (4)** | Hip Roll, Hip Pitch, Knee Pitch, Ankle Roll | `16, 4, 17, 15` |
| **Right Arm (3)** | Shoulder, Upper Arm, Elbow | `32, 33, 25` |
| **Left Arm (3)** | Shoulder, Upper Arm, Elbow | `19, 18, 5` |
| **IMU (I2C `0x68`)** | MPU6050 (Accel + Gyro) | `SDA=21, SCL=22` |
| **ToF (I2C `0x29`)** | VL53L0X (Opponent Range) | `SDA=21, SCL=22` |

> **Power note**: All 14 servos must be powered from a high-current step-down BEC (5 V–6 V, common GND with the ESP32), never from the ESP32 5 V pin.
<img width="900" height="618" alt="cad_fist_bracket" src="https://github.com/user-attachments/assets/92636bcf-e3b8-486f-bcf8-73bdac978805" />

## Repository Layout

```text
├── platformio.ini                 # ESP32 & native unit-test environments
├── include/
│   ├── config.h                   # Pinout, trims, ring geometry, PD gains
│   ├── math_utils.h               # Quintic easing, angle wrapping, median5
│   ├── kinematics.h               # 2-link leg IK, LIPM sway, Pose14
│   ├── balance_controller.h       # Real-time PD pitch/roll stabilizer
│   ├── servo_driver.h             # 14-ch non-blocking trajectory interpolator
│   ├── imu_sensor.h               # MPU6050 complementary filter & fall detector
│   ├── tof_sensor.h               # VL53L0X median/EMA filter & target zones
│   ├── ring_odometry.h            # 1m virtual ring dead-reckoning & geofence
│   ├── motion_library.h           # 14-DOF combat, gait & recovery keyframes
│   └── combat_fsm.h               # Priority-ordered autonomous decision engine
├── src/                           # Module implementations + main.cpp
├── test/                          # Unity unit tests (kinematics, ring, FSM)
└── tools/
    ├── servo_calibration.ino      # Serial utility to zero/trim all 14 servos
    └── sensor_diagnostics.ino     # Live MPU6050 + VL53L0X bench test
```

## Build, Flash & Test

```bash
# Build & upload firmware to ESP32
pio run -e esp32dev -t upload

# Open 115200 baud telemetry monitor
pio device monitor

# Run native C++ unit tests (kinematics, 1m ring geofence, combat FSM)
pio test -e native
```

## Calibration Workflow

1. Flash `tools/servo_calibration.ino` and align all 14 horns using Serial commands (`<id> <offset>`), then copy the printed `SERVO_TRIM_DEG` array into `include/config.h`.
2. Flash `tools/sensor_diagnostics.ino` to verify MPU6050 tilt polarity and VL53L0X distance readings.
3. Flash the main firmware (`pio run -e esp32dev -t upload`). Flip the power switch — the robot stands up, calibrates gyro bias in ~200 ms, and begins autonomous combat.
