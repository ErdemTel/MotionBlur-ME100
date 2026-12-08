# Laptop

`leader_teleop.py` reads the SO-101 leader arm over USB, streams its joint positions to the arm ESP32 (which drives the follower), and saves everything the arm ESP32 reports into CSV files. `sts.py` is the servo driver it imports; keep both in the same folder.

**Setup:** Python 3, then `python -m pip install pyserial`.

**Run:**

```
python leader_teleop.py --leader COM7 --esp COM9
```

`--leader` is the leader arm's adapter port and `--esp` the arm ESP32's port (both in Device Manager → Ports). Close Thonny first. Stop with **Ctrl+C** so the files are saved.

| Option | Use |
|---|---|
| `--log path\name.csv` | choose where the CSVs go (default: `run_<date>_<time>.csv` in the current folder) |
| `--mighty` | read the Mighty over USB and forward it to the arm ESP32, instead of the UART wire (needs `python -m pip install "mighty-protocol @ git+https://github.com/asadm/mighty-protocol.git"`) |
| `--hz` | leader streaming rate, default 50 |

**Output**

- `run_<date>_<time>.csv`: one row per VIO pose with `cam_disp_m, arm_disp_m, lux, booth_light_pct, roller_status, t_s, gap_m, arm_led`.
- `run_<date>_<time>_events.csv`: every lux reading and every booth LED, roller, VIO-state, phase and arm-LED change.

All times are the arm ESP32's clock in seconds, so the two files line up.
