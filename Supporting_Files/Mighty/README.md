# Mighty Camera script

`mighty_uart.lua` runs on the Mighty Camera and streams its VIO to the arm ESP32 over UART (230400 baud, 8N1). It also turns loop closure off, so the raw VIO drift stays visible.

**Install:** plug the Mighty into a computer, open mightycamera.com/code, clear the editor (Ctrl+A, Delete), paste the script and click **Save + Reload**. It runs at every boot from then on. The official recipes stay available under **RESET**.

**Wiring (lens-side 6-pin JST SH):** TXD → arm ESP32 A0 (GPIO18), RXD → A1 (GPIO17), GND → GND, VIN (3–15 V) → VBUS or power the camera from its USB-C. 3.3 V logic only.

**Lines it sends**

| Line | When |
|---|---|
| `POSE,<timestamp_ns>,<seq>,x,y,z,qx,qy,qz,qw,<confidence>` | every fresh valid pose (~60 Hz) |
| `VIO,<code>,<name>,<confidence>,<degraded_flags>,<features>` | on every VIO state change and every 200 ms |

VIO state codes: 0 off, 1 initializing, 2 tracking, 3 degraded, 4 lost, 5 low_light, 6 recovering.

**Check it:** run `ESP32_1_Arm/test_mighty.py` from Thonny on the arm ESP32. Expect about 60 Hz, no sequence gaps and `VIO tracking`.
