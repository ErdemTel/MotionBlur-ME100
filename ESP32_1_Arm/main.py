# main.py - ESP32-S3 Feather: SO-101 follower teleop over USB serial.
# Wiring: servo driver board UART on the RX (GPIO2) / TX (GPIO1) pins, shared GND.
# Laptop sends:  C,min1,max1,...,min6,max6   (leader ranges, ~1/s)
#                T,p1,p2,p3,p4,p5,p6         (leader raw ticks, ~50 Hz)

import sys
import time
import select
import network
import espnow
from machine import UART, Pin, I2C
from sts import Bus, ADDR_GOAL, ADDR_PRESENT

# Printed for the laptop to log (all times = this board's time.ticks_us()):
#   LUX,<t_us>,<lux>                                   BH1750 reading
#   LED,<t_us>,<seq>,<level>,<booth_ms>,<rep>          booth LED change heard

# ---- escape hatch: press BOOT within 2 s after reset -> skip teleop --------
_boot = Pin(0, Pin.IN, Pin.PULL_UP)
print("Press BOOT within 2 s to skip teleop...")
_t = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), _t) < 2000:
    if _boot.value() == 0:
        print("BOOT pressed - teleop skipped, REPL is free.")
        raise SystemExit
    time.sleep_ms(20)

IDS = [1, 2, 3, 4, 5, 6]     # shoulder_pan ... gripper
GRIPPER = 6
MAX_SPEED = 600              # ticks/s per joint (4096 ticks = 360 deg). Raise slowly.
PERIOD_MS = 10               # 100 Hz control loop
CMD_TIMEOUT_MS = 250         # no command for this long -> hold position

arm = Bus(UART(1, baudrate=1000000, tx=1, rx=2, rxbuf=1024, timeout=0))
# mighty = UART(2, baudrate=230400, tx=17, rx=18, rxbuf=8192, timeout=0)

STEP = max(1, MAX_SPEED * PERIOD_MS // 1000)

# ---- BH1750 light sensor (I2C on SCL 41 / SDA 42) -------------------------
BH = 0x23
LUX_MODE = b"\x10"           # continuous high-res: 1 lx steps, ~120 ms per reading
LUX_PERIOD_MS = 120          # (use b"\x13" + 20 ms for fast, 4 lx-step readings)
Pin(21, Pin.OUT, value=1)    # Feather I2C/TFT power rail
time.sleep_ms(10)
i2c = I2C(0, scl=Pin(41), sda=Pin(42), freq=100000)
lux_ok = BH in i2c.scan()
if lux_ok:
    i2c.writeto(BH, b"\x01")     # power on
    i2c.writeto(BH, LUX_MODE)
else:
    print("WARN: BH1750 not found on I2C - lux logging off")
lux = -1.0
last_lux = time.ticks_ms()

# ---- ESP-NOW: hear the booth's LED changes ---------------------------------
_sta = network.WLAN(network.STA_IF)
_sta.active(True)
try:
    _sta.disconnect()
except OSError:
    pass
en = espnow.ESPNow()
en.active(True)
led_events = []              # filled by the callback, printed by the main loop
_last_seq = -1
booth_level = None


def _on_espnow(e):
    # Runs as soon as a packet arrives (also during sleep_ms), so the
    # timestamp is taken within ~1-2 ms of the booth changing the light.
    global _last_seq
    while True:
        mac, msg = e.irecv(0)
        if mac is None:
            return
        t = time.ticks_us()
        try:
            f = bytes(msg).split(b",")
            if f[0] == b"LED" and len(f) == 5:
                seq = int(f[1])
                if seq != _last_seq:          # first copy of this change only
                    _last_seq = seq
                    led_events.append((t, seq, int(f[2]), int(f[3]), int(f[4])))
        except ValueError:
            pass


en.irq(_on_espnow)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ---- startup: read follower calibration and current pose ----------------
F_MIN, F_MAX = arm.read_limits(IDS)
print("FOLLOWER min", F_MIN)
print("FOLLOWER max", F_MAX)
if None in F_MIN or None in F_MAX:
    print("ERROR: a servo did not answer. Check wiring, jumper A, power, IDs.")
    raise SystemExit

goal = arm.read_positions(IDS)
if None in goal:
    print("ERROR: could not read present positions:", goal)
    raise SystemExit

# goal = where the arm already is, THEN torque on -> no jump
arm.sync_write_word(ADDR_GOAL, IDS, goal)
arm.torque(True)
print("TORQUE ON, holding", goal)

L_MIN = L_MAX = None
target = None
last_cmd = time.ticks_ms()
n_cmd = 0
last_report = time.ticks_ms()

poll = select.poll()
poll.register(sys.stdin, select.POLLIN)


def map_joint(k, raw):
    lmin, lmax = L_MIN[k], L_MAX[k]
    fmin, fmax = F_MIN[k], F_MAX[k]
    if IDS[k] == GRIPPER:
        # gripper: leader trigger range -> follower jaw range
        if lmax == lmin:
            return goal[k]
        t = fmin + (raw - lmin) * (fmax - fmin) // (lmax - lmin)
    else:
        # joints: same angle away from each arm's calibrated middle
        t = (fmin + fmax) // 2 + (raw - (lmin + lmax) // 2)
    return clamp(t, fmin, fmax)


def handle(line):
    global L_MIN, L_MAX, target, last_cmd, n_cmd
    try:
        if line.startswith("C,"):
            v = [int(x) for x in line[2:].split(",")]
            if len(v) == 12:
                L_MIN, L_MAX = v[0::2], v[1::2]
        elif line.startswith("T,") and L_MIN is not None:
            raw = [int(x) for x in line[2:].split(",")]
            if len(raw) == 6:
                target = [map_joint(k, raw[k]) for k in range(6)]
                last_cmd = time.ticks_ms()
                n_cmd += 1
    except ValueError:
        pass  # garbled line


while True:
    t0 = time.ticks_ms()

    while poll.poll(0):
        handle(sys.stdin.readline().strip())

    fresh = time.ticks_diff(t0, last_cmd) < CMD_TIMEOUT_MS
    if target is not None and fresh:
        goal = [g + clamp(t - g, -STEP, STEP) for g, t in zip(goal, target)]
        arm.sync_write_word(ADDR_GOAL, IDS, goal)

    # --- light sensor ---
    if lux_ok and time.ticks_diff(t0, last_lux) >= LUX_PERIOD_MS:
        last_lux = t0
        try:
            d = i2c.readfrom(BH, 2)
            t_lux = time.ticks_us()
            lux = ((d[0] << 8) | d[1]) / 1.2
            print("LUX,%d,%.1f" % (t_lux, lux))
        except OSError:
            pass

    # --- booth LED changes (timestamped in the callback) ---
    while led_events:
        t_ev, seq, lvl, bms, rep = led_events.pop(0)
        booth_level = lvl
        print("LED,%d,%d,%d,%d,%d" % (t_ev, seq, lvl, bms, rep))

    # --- hooks for later: poll_mighty(), read follower positions, log ---

    if time.ticks_diff(t0, last_report) > 1000:
        state = "WAIT_CAL" if L_MIN is None else ("TELEOP" if fresh else "HOLD")
        print(state, "cmds/s", n_cmd, "lux %.0f" % lux, "booth", booth_level, "goal", goal)
        n_cmd = 0
        last_report = t0

    dt = time.ticks_diff(time.ticks_ms(), t0)
    if dt < PERIOD_MS:
        time.sleep_ms(PERIOD_MS - dt)
