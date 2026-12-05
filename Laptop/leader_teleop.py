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


class RunLogger:
    """Writes the arm ESP32's LUX/LED lines to CSV on one unwrapped clock.

    All times come from the arm ESP32's time.ticks_us(), which wraps every
    2**30 us (~17.9 min); arm_t_s keeps counting across wraps.
    Columns: kind, arm_t_s, value (lux or LED %), seq, booth_ms, rep
    """

    WRAP = 1 << 30

    def __init__(self, path):
        self.path = path
        self.f = open(path, "w", newline="")
        self.f.write("kind,arm_t_s,value,seq,booth_ms,rep\n")
        self.offset = 0
        self.prev = None
        self.rows = 0
        print("Logging LUX/LED rows to", path)

    def _t(self, t_us):
        if self.prev is not None:
            if t_us < self.prev - self.WRAP // 2:      # wrapped forward
                self.offset += self.WRAP
            elif t_us > self.prev + self.WRAP // 2:    # late row from before a wrap
                return (t_us + self.offset - self.WRAP) / 1e6
        self.prev = t_us
        return (t_us + self.offset) / 1e6

    def handle(self, s):
        f = s.split(",")
        try:
            if f[0] == "LUX" and len(f) == 3:
                self.f.write(f"LUX,{self._t(int(f[1])):.6f},{f[2]},,,\n")
            elif f[0] == "LED" and len(f) == 6:
                t = self._t(int(f[1]))
                self.f.write(f"LED,{t:.6f},{f[3]},{f[2]},{f[4]},{f[5]}\n")
                late = "" if f[5] == "0" else f"  (heard on re-send {f[5]}, timestamp is late)"
                print(f"[booth] LED {f[3]}% (seq {f[2]}) at arm t={t:.3f} s{late}")
            else:
                return False
        except ValueError:
            return False
        self.rows += 1
        return True

    def flush(self):
        self.f.flush()

    def close(self):
        self.f.close()
        print(f"Saved {self.rows} rows to {self.path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--leader", required=True, help="leader adapter port, e.g. COM5")
    ap.add_argument("--esp", required=True, help="ESP32 port, e.g. COM7")
    ap.add_argument("--hz", type=float, default=50)
    ap.add_argument("--log", default=None, help="CSV file (default run_<date>_<time>.csv)")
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
