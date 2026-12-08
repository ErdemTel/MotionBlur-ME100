# MotionBlur

A training setup for SLAM enhancement. An SO-101 arm moves a **Mighty Camera** (our SLAM device) through a test booth while two independent variables are changed in an automated schedule: **environment brightness** (booth LED) and **motion in the environment** (stepper-driven rollers that scroll printed sheets on the walls). The goal is to measure how the camera's visual–inertial odometry (VIO) degrades under different combinations of these environment conditions in an automated schedule.

## Overview

Robots that move on their own, like drones or warehouse arms, have to keep track of their position. Many use visual-inertial odometry (VIO): a camera follows patterns in the scene across images, a motion sensor measures turning and acceleration, and together they tell the robot how far it has moved.

VIO works best when the scene is still and well lit. Dim light or moving objects make its position estimate drift.

MotionBlur is an automated booth for testing this. On a set schedule, it scrolls the patterned sheets on its walls and changes the ceiling light, so the camera sees each condition alone and in combination. It sends every change, with its time, to the ESP32 that runs our robot arm.

The camera is mounted on that arm. From the arm's joint angles (forward kinematics) we know the camera's true path. The ESP32 compares it with the path the camera estimates for itself, and the difference is the drift.

If the drift grows past a set limit, an LED on the arm turns on, so a tracking failure is visible right away.

Every reading is saved on the same clock, so each change in the booth can be matched with the drift it caused, showing which conditions VIO can't handle.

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
- **SO-101 follower servos** (6 × Feetech STS3215, arm ESP32): move the camera through the booth, copying the leader arm by teleoperation. Their built-in encoders are the joint encoders listed above.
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

**Output:** `run_<date>_<time>.csv`, one row per VIO pose: camera displacement, arm displacement, lux, booth light level, roller status, timestamp, gap, arm LED. `_events.csv` logs every LED, roller, VIO-state and arm-LED change on the same clock.
