# Slam101

A training setup for SLAM enhancement. An SO-101 arm moves a **Mighty Camera** (our SLAM device) through a test booth while two independent variables are changed: **environment brightness** (booth LED) and **motion in the environment** (stepper-driven rollers that scroll printed sheets on the walls). The goal is to measure how the camera's visual–inertial odometry (VIO) degrades under each condition.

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
- **Arm LED** (on the camera mount, arm ESP32): lights up when VIO is degraded, e.g. when motion is detected or light is too low.

## Files

| Folder | File | Role |
|---|---|---|
| `ESP32_1_Arm/` | `main.py` | Follower teleop, BH1750 readings, timestamps booth events |
| | `sts.py` | Feetech STS3215 servo bus driver |
| `ESP32_2_Booth/` | `main.py` | LED brightness sweep (5 s per level) + ESP-NOW broadcast |
| | `rollers.py` | Roller calibration and positioning (`calib.json` on the board) |
| | `roller_led_test.py` | Motor and LED hardware test |
| `Laptop/` | `leader_teleop.py` | Reads the leader arm, streams it to the arm ESP32, saves the timestamped CSV |
| | `sts.py` | Same servo driver, imported by `leader_teleop.py` |

Save each ESP32 folder to its board (MicroPython, `main.py` auto-starts; tap RESET then BOOT within 2 s to reach the REPL). Run teleop with `python leader_teleop.py --leader COMx --esp COMy`.

**Status:** teleop, the booth LED sweep, and lux/LED-change logging on one clock work. Next: Mighty VIO over UART, joint-angle logging, roller motion runs, and the Arm LED trigger.
