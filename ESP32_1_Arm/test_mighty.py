# test_mighty.py - run from Thonny (not saved to the board) to check the
# Mighty Camera's UART link before it gets merged into main.py.
# Wiring: Mighty TXD -> A0 (GPIO18), Mighty RXD -> A1 (GPIO17), GND -> GND,
#         Mighty VIN -> VBUS (or power the Mighty from its own USB-C).
# Expects mighty_uart.lua (or the official high-rate recipe) on the Mighty:
#   POSE,<timestamp_ns>,<sequence>,x,y,z,qx,qy,qz,qw[,<confidence>]
#   VIO,<code>,<name>,<confidence>,<degraded_flags>,<features>   (mighty_uart.lua only)
import time
from machine import UART

RUN_S = 20
mighty = UART(2, baudrate=230400, tx=17, rx=18, rxbuf=8192, timeout=0)

buf = b""
raw_bytes = 0
n_pose = n_pose_total = 0
gaps = 0
last_seq = None
latest = None
vio = "no VIO lines (official recipe?)"
t_start = t_print = time.ticks_ms()

while time.ticks_diff(time.ticks_ms(), t_start) < RUN_S * 1000:
    k = mighty.any()
    if k:
        chunk = mighty.read(k)
        raw_bytes += len(chunk)
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            f = line.strip().split(b",")
            if f[0] == b"VIO" and len(f) == 6:
                vio = "%s conf %s features %s" % (f[2].decode(), f[3].decode(), f[5].decode())
            if f[0] == b"POSE" and len(f) in (10, 11):
                try:
                    seq = int(f[2])
                    latest = [float(v) for v in f[3:6]]
                except ValueError:
                    continue
                if last_seq is not None and seq != last_seq + 1:
                    gaps += 1
                last_seq = seq
                n_pose += 1
                n_pose_total += 1
        if len(buf) > 512:  # no newline for a long time -> wrong baud/garbage
            buf = buf[-128:]

    now = time.ticks_ms()
    if time.ticks_diff(now, t_print) >= 1000:
        if raw_bytes == 0:
            print("no bytes at all: check TX->A0, GND, power, recipe running")
        elif n_pose == 0:
            print("bytes but no POSE lines (%d B): baud mismatch, or VIO not running yet "
                  "- move the camera over a textured scene. VIO: %s" % (raw_bytes, vio))
        else:
            print("%2d Hz  seq gaps %d  xyz %.3f %.3f %.3f  VIO %s"
                  % (n_pose, gaps, latest[0], latest[1], latest[2], vio))
        n_pose = 0
        raw_bytes = 0
        t_print = now

print("done:", n_pose_total, "poses in", RUN_S, "s, gaps", gaps)
