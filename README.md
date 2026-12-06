# MotionBlur

A training setup for SLAM enhancement. An SO-101 arm moves a **Mighty Camera** (our SLAM device) through an automated test booth while two independent variables are changed: **environment brightness** (booth LED) and **motion in the environment** (stepper-driven rollers that scroll printed sheets on the walls). The goal is to measure how the camera's visual–inertial odometry (VIO) degrades under different combinations of conditions in an automated schedule.

## Overview

Any machine that navigates on its own, whether an aerial courier or a factory manipulator, needs a running estimate of its own position. A common way to get one is to pair a camera with an inertial sensor: the robot follows how visual features slide across consecutive images, fuses that with accelerometer and gyroscope data, and integrates the result into a trajectory. This is visual-inertial odometry (VIO).

The method assumes the surroundings hold still and stay evenly lit. Dim the room or set part of the scene in motion, and the position estimate starts to wander off.

MotionBlur is an automated test booth that measures where that failure begins and what triggers it. On a fixed timetable, the booth either scrolls its printed wall sheets or steps the ceiling light through brightness levels, and it reports each change, stamped with its time, to the ESP32 running the robot arm.

That arm carries the camera. Reading every joint angle and running forward kinematics yields where the camera really went, which serves as ground truth. The arm's ESP32 sets this against the trajectory the camera reports for itself, and the mismatch between them is the drift.

Whenever the drift exceeds a set limit, an LED mounted on the arm switches on, so a tracking failure is visible the instant it happens.

All measurements are recorded against a single clock, so each scene change can be lined up with the drift that followed, revealing which conditions VIO cannot handle.

## Why VIO and SLAM matter

A robot has to know where it is before it can navigate, map, or manipulate. GPS fails indoors and motion capture needs a fixed lab, so drones, mobile robots, and AR headsets estimate their own motion onboard with SLAM. VIO is the light, cheap core of many SLAM systems: it fuses a camera with an IMU. Its weak points are exactly our two variables: low light leaves the camera too few features to track, and moving scenery breaks the assumption that the world is static. Quantifying those failures is the first step toward correcting them.

## Why two ESP32s

- **ESP32 1 – Arm** (Adafruit ESP32-S3 TFT Feather): drives the SO-101 follower (teleoperated from a leader arm on the laptop), reads the sensors, and timestamps everything on one clock.
- **ESP32 2 – Booth** (ESP32-S3): runs the environment schedule on its own (LED brightness, roller motion) and broadcasts every change over ESP-NOW. The arm ESP32 stamps each change on arrival (~1–2 ms), so environment changes and VIO changes land on the same timeline without manual syncing.

## Sensors

- **Brightness sensor** (BH1750, arm ESP32): measures the light actually reaching the camera, so brightness is recorded in lux, not only as an LED setting.
- **Joint encoders** (STS3215 servos in the follower arm): give the arm's true pose, the ground truth that VIO is compared against.
- **Camera VIO** (Mighty Camera, UART to arm ESP32): the pose estimate under test, which is the dependent variable.

## Actuators

- **Booth LED** (12 V strip via XY-MOS PWM, booth ESP32): sets environment brightness.
- **Roller step motors** (3 × TB6600, booth ESP32): scroll the wall sheets to put motion in the scene.
- **Arm LED** (on the camera mount, arm ESP32): lights up when VIO is degraded, i.e. when the camera's own displacement and the arm's FK displacement differ by more than 3 cm, or VIO stops.

## Files

| Folder | File | Role |
|---|---|---|
| `ESP32_1_Arm/` | `main.py` | Teleop, joint FK vs Mighty VIO comparison, BH1750, arm LED, timestamps everything |
| | `fk.py` | SO-101 forward kinematics (same URDF as the MotionBlur research repo) |
| | `sts.py` | Feetech STS3215 servo bus driver |
| | `test_mighty.py` | Checks the Mighty UART link (run from Thonny) |
| `ESP32_2_Booth/` | `main.py` | LED brightness loop (5 s per level) and roller up/down cycle, reported over ESP-NOW |
| | `rollers.py` | Roller calibration and positioning (`calib.json` on the board) |
| | `roller_led_test.py` | Motor and LED hardware test |
| `Supporting_Files/Mighty/` | `mighty_uart.lua` | Runs on the camera: sends VIO poses and VIO state over UART |
| `Supporting_Files/Laptop/` | `leader_teleop.py` | Reads the leader arm, streams it to the arm ESP32, saves the CSVs |
| | `sts.py` | Same servo driver, imported by `leader_teleop.py` |

Save each ESP32 folder to its board (MicroPython, `main.py` auto-starts; tap RESET then BOOT within 2 s to reach the REPL), and `mighty_uart.lua` in the Mighty's code editor (see the READMEs in `Supporting_Files/`). Run `python leader_teleop.py --leader COMx --esp COMy`, hold the arm still for 1 s to anchor, then teleop.

**Output:** `run_<date>_<time>.csv`, one row per VIO pose: camera displacement, arm displacement, lux, roller status, timestamp, gap, arm LED. `_events.csv` logs every LED, roller, VIO-state and arm-LED change on the same clock.
