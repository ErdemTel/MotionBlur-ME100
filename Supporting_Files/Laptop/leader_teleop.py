# leader_teleop.py - runs on the laptop. Reads the SO-101 leader over USB and
# streams its raw joint ticks to the ESP32. All mapping/safety is on the ESP32.
#
#   pip install pyserial
#   python leader_teleop.py --leader COM5 --esp COM7
#
# Keep sts.py in the same folder as this script.

import argparse
import time

import serial

from sts import Bus

IDS = [1, 2, 3, 4, 5, 6]


class SerialUART:
    """Gives pyserial the any()/read()/write() interface sts.Bus expects."""

    def __init__(self, port, baud):
        self.s = serial.Serial(port, baud, timeout=0)

    def any(self):
        return self.s.in_waiting

    def read(self, n):
        return self.s.read(n)

    def write(self, b):
        return self.s.write(b)


class MightyBridge:
    """Reads the Mighty over USB with the official SDK (as the MotionBlur research repo does) and
    turns its poses and VIO states into the same lines mighty_uart.lua sends over UART:
        POSE,<timestamp_ns>,<seq>,x,y,z,qx,qy,qz,qw,<confidence>
        VIO,<code>,<name>,<confidence>,<degraded_flags>,<features>
    SDK callbacks run on the SDK's thread, so lines are queued; the main loop writes them."""

    NAMES = {0: "off", 1: "initializing", 2: "tracking", 3: "degraded", 4: "lost", 5: "low_light", 6: "recovering"}

    def __init__(self, url=None):
        import queue

        import mighty_sdk

        self.q = queue.Queue(maxsize=2000)
        self.seq = 0
        self.poses = 0
        device = mighty_sdk.MightyWebDevice(base_url=url)
        self.client = mighty_sdk.MightyClient(device, auto_reconnect=False, loopclosure=False)
        self.client.on_pose(self._on_pose)
        self.client.on_vio_state(self._on_vio)
        self.client.connect()
        time.sleep(1.0)
        r = self.client.start_vio()          # answers ok=false if VIO already runs: harmless
        print("Mighty start_vio:", r.get("ok") if isinstance(r, dict) else r)
        r = self.client.set_loop_closure_enabled(False)
        print("Mighty loop closure off:", r.get("ok") if isinstance(r, dict) else r)

    def _put(self, line):
        try:
            self.q.put_nowait(line)
        except Exception:
            pass                              # queue full: drop rather than block the SDK thread

    def _on_pose(self, p):
        if not p.get("is_public") or p.get("pose_type") != "body":
            return
        pos = p.get("position_m")
        if not pos:
            return
        q = p.get("orientation_xyzw") or (0.0, 0.0, 0.0, 1.0)
        self.seq = p.get("sequence", self.seq + 1)
        self.poses += 1
        self._put("POSE,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f\n" % (
            int(p["timestamp_ns"]), self.seq, pos[0], pos[1], pos[2], q[0], q[1], q[2], q[3],
            float(p.get("confidence", -1.0))))

    def _on_vio(self, s):
        code = s.get("state")
        if code is None:
            return
        self._put("VIO,%d,%s,%.2f,%d,%d\n" % (
            code, self.NAMES.get(code, str(code)), float(s.get("pose_confidence") or 0.0),
            int(s.get("degraded_reason_flags") or 0), int(s.get("feature_count") or 0)))

    def drain(self, esp):
        out = []
        while True:
            try:
                out.append(self.q.get_nowait())
            except Exception:
                break
        if out:
            esp.write("".join(out).encode())


class RunLogger:
    """Writes what the arm ESP32 prints into two CSVs. Every time is the arm ESP32's clock
    (microseconds since it booted, never wraps), so rows and events line up exactly.

    <name>.csv         one row per Mighty VIO pose (~60 Hz), the main dataset
    <name>_events.csv  every lux reading, booth LED / roller change, phase and arm-LED change
    """

    ROW_HEADER = "cam_disp_m,arm_disp_m,lux,booth_light_pct,roller_status,t_s,gap_m,arm_led\n"

    def __init__(self, path):
        base = path[:-4] if path.endswith(".csv") else path
        self.path, self.ev_path = base + ".csv", base + "_events.csv"
        self.f = open(self.path, "w", newline="")
        self.f.write(self.ROW_HEADER)
        self.ev = open(self.ev_path, "w", newline="")
        self.ev.write("kind,t_s,value,seq,booth_ms,rep,note\n")
        self.rows = 0
        print("Logging to", self.path, "and", self.ev_path)

    def handle(self, s):
        f = s.split(",")
        k = f[0]
        try:
            if k == "ROW" and len(f) == 24:
                t = int(f[1]) / 1e6
                roll = {"1": "Moving up", "-1": "Moving down", "0": "Stationary"}.get(f[15], "Unknown")
                light = "" if f[16] == "-1" else f[16]       # booth ceiling LED %, empty until heard
                self.f.write(",".join([f[4], f[8], f[14], light, roll, f"{t:.6f}", f[12], f[13]]) + "\n")
                self.rows += 1
            elif k == "LUX" and len(f) == 3:
                self.ev.write(f"LUX,{int(f[1]) / 1e6:.6f},{f[2]},,,,\n")
            elif k in ("LED", "ROLL") and len(f) == 6:
                t = int(f[1]) / 1e6
                self.ev.write(f"{k},{t:.6f},{f[3]},{f[2]},{f[4]},{f[5]},\n")
                what = f"LED {f[3]}%" if k == "LED" else "rollers " + {"1": "Moving up", "-1": "Moving down"}.get(f[3], "Stationary")
                late = "" if f[5] == "0" else f"  (heard on re-send {f[5]}: timestamp late)"
                print(f"[booth] {what} at t={t:.3f} s{late}")
            elif k == "VIO" and len(f) == 7:
                t = int(f[1]) / 1e6
                self.ev.write(f"VIO,{t:.6f},{f[2]},,,,{f[3]} conf={f[4]} degraded_flags={f[5]} features={f[6]}\n")
                print(f"[camera] VIO {f[3]} (confidence {f[4]}, degraded flags {f[5]}, features {f[6]}) at t={t:.3f} s")
            elif k == "PHASE" and len(f) == 4:
                t = int(f[1]) / 1e6
                self.ev.write(f"PHASE,{t:.6f},{f[2]},,,,{f[3]}\n")
                print(f"[arm] phase {f[2]} ({f[3]}) at t={t:.3f} s")
            elif k == "ARMLED" and len(f) == 4:
                t = int(f[1]) / 1e6
                self.ev.write(f"ARMLED,{t:.6f},{f[2]},,,,{f[3]}\n")
                print(f"[arm] LED {'ON' if f[2] == '1' else 'off'} ({f[3]}) at t={t:.3f} s")
            else:
                return False
        except ValueError:
            return False
        return True

    def flush(self):
        self.f.flush()
        self.ev.flush()

    def close(self):
        self.f.close()
        self.ev.close()
        print(f"Saved {self.rows} pose rows to {self.path} (events in {self.ev_path})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--leader", required=True, help="leader adapter port, e.g. COM5")
    ap.add_argument("--esp", required=True, help="ESP32 port, e.g. COM7")
    ap.add_argument("--hz", type=float, default=50)
    ap.add_argument("--log", default=None, help="CSV file (default run_<date>_<time>.csv)")
    ap.add_argument("--mighty", action="store_true",
                    help="forward the Mighty (USB, official SDK) to the ESP32 instead of the UART wire")
    ap.add_argument("--mighty-url", default=None, help="Mighty address if auto-discovery fails")
    a = ap.parse_args()

    leader = Bus(SerialUART(a.leader, 1_000_000))
    esp = serial.Serial(a.esp, 115200, timeout=0)

    leader.torque(False)  # leader must be free to move by hand
    mins, maxs = leader.read_limits(IDS)
    print("LEADER min", mins)
    print("LEADER max", maxs)
    if None in mins or None in maxs:
        raise SystemExit("A leader servo did not answer - check port, power, IDs.")
    cal = "C," + ",".join(f"{lo},{hi}" for lo, hi in zip(mins, maxs)) + "\n"

    logger = RunLogger(a.log or time.strftime("run_%Y%m%d_%H%M%S.csv"))
    bridge = MightyBridge(a.mighty_url) if a.mighty else None
    last_flush = 0.0

    period = 1.0 / a.hz
    last_cal = 0.0
    rx = b""
    misses = 0
    t_start = time.monotonic()
    heard_esp = False
    warned = False
    print("Streaming. Ctrl+C to stop (follower will hold its pose).")
    try:
        while True:
            t0 = time.monotonic()

            if t0 - last_cal > 1.0:  # resend so an ESP32 reset recovers
                esp.write(cal.encode())
                last_cal = t0

            if bridge is not None:
                bridge.drain(esp)

            q = leader.read_positions(IDS)
            if None in q:
                misses += 1
            else:
                esp.write(("T," + ",".join(map(str, q)) + "\n").encode())

            # print the ESP32's status lines (and keep its USB buffer drained)
            got = esp.read(esp.in_waiting or 0)
            if got:
                heard_esp = True
            rx += got
            if not heard_esp and not warned and t0 - t_start > 3:
                print("!! No output from the ESP32 after 3 s. Is main.py running on it?\n"
                      "   Stop this script, press RESET on the Feather, wait 3 s, start again.")
                warned = True
            while b"\n" in rx:
                line, rx = rx.split(b"\n", 1)
                s = line.decode(errors="replace").strip()
                if logger.handle(s):
                    continue
                print("[esp]", s)

            if t0 - last_flush > 1.0:
                logger.flush()
                last_flush = t0

            sleep = period - (time.monotonic() - t0)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        print(f"Stopped. Leader read misses: {misses}")
    finally:
        logger.close()


if __name__ == "__main__":
    main()
