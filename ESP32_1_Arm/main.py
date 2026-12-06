# main.py - ARM ESP32 (Adafruit ESP32-S3 TFT Feather)
#  * SO-101 follower teleop (leader on the laptop over USB)
#  * reads joint encoders (50 Hz) -> FK -> camera point on the gripper
#  * reads Mighty VIO poses over UART -> camera displacement
#  * reads the BH1750 light sensor, hears booth LED / roller events (ESP-NOW)
#  * compares camera (VIO) and arm (FK) displacements; the arm LED lights when they disagree
#    by more than GAP_THRESHOLD_M or VIO poses stop. Mighty's VIO state is logged alongside.
# Every value is stamped on THIS board's clock (now_us, never wraps) and printed
# for leader_teleop.py, which writes the CSVs.
#
# Camera data arrives either over UART (mighty_uart.lua on the Mighty) or forwarded by the
# laptop over USB (leader_teleop.py --mighty); both feed the same code.
# Pins: follower bus UART1 RX=GPIO2 TX=GPIO1 | Mighty UART2 RX=GPIO18(A0) TX=GPIO17(A1)
#       BH1750 I2C SCL=41 SDA=42 (GPIO21 powers the rail) | arm LED GPIO5 (D5)
# REPL: tap RESET, then press BOOT within 2 s.

import sys
import time
import select
import network
import espnow
from machine import UART, Pin, I2C
from sts import Bus, ADDR_GOAL, ADDR_PRESENT
import fk

# ---- settings ---------------------------------------------------------------
LED_MODE = "gap"             # "gap": LED on when the displacement gap > GAP_THRESHOLD_M (or poses stop)
                             # "vio_state": LED on unless Mighty reports TRACKING
                             # "either": on for either reason
GAP_THRESHOLD_M = 0.03       # |camera displacement| vs |arm displacement| difference that counts as a gap
VIO_STALE_MS = 1000          # no VIO state line this long -> state unknown -> LED on (vio_state mode)
POSE_TIMEOUT_MS = 500        # no VIO pose this long -> VIO lost -> arm LED on
REANCHOR_MS = 2000           # no VIO pose this long -> wait for a new still hold (VIO may have reset)
REANCHOR_STATES = (0, 1, 4, 6)  # off, initializing, lost, recovering: odom may jump -> re-anchor
HOLD_S = 1.0                 # the arm must be still this long to anchor both displacements at zero
HOLD_TOL_DEG = 0.5           # "still" = every joint within this of where it was
POSE_LAG_MS = 0              # Mighty's processing delay, if measured later; applied before FK lookup
TRACK_CAMERA_POINT = True    # True: camera point on the gripper; False: gripper_link origin
JOINT_PERIOD_MS = 20         # joint encoder reads (50 Hz)
LUX_PERIOD_MS = 120          # BH1750 continuous high-res: ~120 ms per reading
MAX_SPEED = 600              # teleop speed limit, ticks/s per joint
PERIOD_MS = 10
CMD_TIMEOUT_MS = 250

IDS = [1, 2, 3, 4, 5, 6]
ARM_IDS = [1, 2, 3, 4, 5]    # shoulder_pan ... wrist_roll (the gripper jaw does not move the camera)
GRIPPER = 6
BCAST = b"\xff" * 6

# ---- escape hatch -----------------------------------------------------------
_boot = Pin(0, Pin.IN, Pin.PULL_UP)
print("Press BOOT within 2 s to skip...")
_t = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), _t) < 2000:
    if _boot.value() == 0:
        print("BOOT pressed - skipped, REPL is free.")
        raise SystemExit
    time.sleep_ms(20)

# ---- one clock that never wraps ---------------------------------------------
_clk_last = time.ticks_us()
_clk_total = 0


def now_us():
    global _clk_last, _clk_total
    t = time.ticks_us()
    _clk_total += time.ticks_diff(t, _clk_last)
    _clk_last = t
    return _clk_total


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ---- follower ---------------------------------------------------------------
arm = Bus(UART(1, baudrate=1000000, tx=1, rx=2, rxbuf=1024, timeout=0))
F_MIN, F_MAX = arm.read_limits(IDS)
print("FOLLOWER min", F_MIN)
print("FOLLOWER max", F_MAX)
if None in F_MIN or None in F_MAX:
    print("ERROR: a servo did not answer. Check wiring, power, IDs.")
    raise SystemExit
goal = arm.read_positions(IDS)
if None in goal:
    print("ERROR: could not read present positions:", goal)
    raise SystemExit
arm.sync_write_word(ADDR_GOAL, IDS, goal)
arm.torque(True)
print("TORQUE ON, holding", goal)
STEP = max(1, MAX_SPEED * PERIOD_MS // 1000)

# ---- arm LED, light sensor, Mighty UART ---------------------------------------
arm_led = Pin(5, Pin.OUT, value=0)
BH = 0x23
Pin(21, Pin.OUT, value=1)
time.sleep_ms(10)
i2c = I2C(0, scl=Pin(41), sda=Pin(42), freq=100000)
lux_ok = BH in i2c.scan()
if lux_ok:
    i2c.writeto(BH, b"\x01")
    i2c.writeto(BH, b"\x10")
else:
    print("WARN: BH1750 not found - lux column will be -1")
lux = -1.0
mighty = UART(2, baudrate=230400, tx=17, rx=18, rxbuf=8192, timeout=0)

# ---- ESP-NOW: booth events in, GO out -------------------------------------------
_sta = network.WLAN(network.STA_IF)
_sta.active(True)
try:
    _sta.disconnect()
except OSError:
    pass
en = espnow.ESPNow()
en.active(True)
en.add_peer(BCAST)
events = []                  # (kind, t_us, seq, value, booth_ms, rep), filled by the callback
_last_seq = {}
roller = None                # 1 moving, 0 stationary, None unknown
booth_led = -1


def _on_espnow(e):
    while True:
        mac, msg = e.irecv(0)
        if mac is None:
            return
        t = now_us()
        try:
            f = bytes(msg).split(b",")
            if len(f) == 5 and f[0] in (b"LED", b"ROLL"):
                kind, seq = f[0].decode(), int(f[1])
                if _last_seq.get(kind) != seq:
                    _last_seq[kind] = seq
                    events.append((kind, t, seq, int(f[2]), int(f[3]), int(f[4])))
        except ValueError:
            pass


en.irq(_on_espnow)

# ---- joint samples and interpolation ----------------------------------------------
joint_buf = []               # (t_us, (deg x5)), newest last, ~0.6 s


def read_joints():
    t0 = now_us()
    raw = arm.sync_read_word(ADDR_PRESENT, ARM_IDS)
    t1 = now_us()
    if None in raw:
        return None
    q = tuple(fk.raw_to_deg(raw[k], F_MIN[k], F_MAX[k]) for k in range(5))
    joint_buf.append(((t0 + t1) // 2, q))
    if len(joint_buf) > 30:
        joint_buf.pop(0)
    return q


def joints_at(t):
    if not joint_buf or t < joint_buf[0][0]:
        return None
    last_t, last_q = joint_buf[-1]
    if t >= last_t:
        return last_q if t - last_t < 60000 else None
    for k in range(len(joint_buf) - 1, 0, -1):
        ta, qa = joint_buf[k - 1]
        tb, qb = joint_buf[k]
        if ta <= t <= tb:
            w = (t - ta) / (tb - ta) if tb > ta else 0.0
            return tuple(a + (b - a) * w for a, b in zip(qa, qb))
    return None


def arm_point(q):
    if TRACK_CAMERA_POINT:
        return fk.tracked_point(q)
    return fk.base_gripper(q)[1]


# ---- Mighty device clock -> this clock: fastest arrival per 2 s window --------------
_off_cur = None
_off_prev = None
_off_win = 0


def pose_time(ts_us, t_arr):
    global _off_cur, _off_prev, _off_win
    off = t_arr - ts_us
    if _off_cur is None or off < _off_cur:
        _off_cur = off
    if t_arr - _off_win > 2000000:
        _off_prev, _off_cur, _off_win = _off_cur, None, t_arr
    best = _off_prev if _off_prev is not None else _off_cur
    if _off_cur is not None and _off_cur < best:
        best = _off_cur
    return ts_us + best - POSE_LAG_MS * 1000


# ---- run state ---------------------------------------------------------------------
phase = "WAIT"               # WAIT -> (still hold, poses arriving) -> RUN
still_ref = None
still_since = 0
hold_n = 0
hold_cam = [0.0, 0.0, 0.0]
hold_arm = [0.0, 0.0, 0.0]
anchor_cam = anchor_arm = None
last_pose_t = None
last_pose_seq = None
led_on = False
gap = -1.0
vio_code = -1                # Mighty VIO state code, -1 = never heard
vio_name = "unknown"
vio_conf = -1.0
last_vio_t = None
pose_conf = -1.0
TRACKING = 2
n_pose = 0
last_go = 0


started = False              # True after the first anchor of this boot


def set_phase(p, why):
    global phase, hold_n, hold_cam, hold_arm, gap, started
    phase = p
    if p == "RUN":
        started = True
    hold_n, hold_cam, hold_arm = 0, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    if p == "WAIT":
        gap = -1.0
    print("PHASE,%d,%s,%s" % (now_us(), p, why))


def update_still(q, t):
    global still_ref, still_since, hold_n, hold_cam, hold_arm
    if still_ref is None or max(abs(a - b) for a, b in zip(q, still_ref)) > HOLD_TOL_DEG:
        still_ref, still_since = q, t
        hold_n, hold_cam, hold_arm = 0, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]


def on_vio(f, t_arr):
    global vio_code, vio_name, vio_conf, last_vio_t
    code = int(f[1])
    last_vio_t = t_arr
    if code != vio_code:
        print("VIO,%d,%d,%s,%s,%s,%s" % (t_arr, code, f[2].decode(), f[3].decode(), f[4].decode(), f[5].decode()))
        if phase == "RUN" and code in REANCHOR_STATES:
            set_phase("WAIT", "vio_" + f[2].decode())
    vio_code, vio_name, vio_conf = code, f[2].decode(), float(f[3])


def on_pose(f, t_arr):
    global last_pose_t, last_pose_seq, anchor_cam, anchor_arm, gap, n_pose, hold_n, pose_conf
    seq = int(f[2])
    if last_pose_seq is not None and seq < last_pose_seq and phase == "RUN":
        set_phase("WAIT", "vio_restarted")
    last_pose_seq = seq
    last_pose_t = t_arr
    n_pose += 1
    pose_conf = float(f[10]) if len(f) == 11 else -1.0
    t = pose_time(int(f[1]) // 1000, t_arr)
    q = joints_at(t)
    if q is None:
        return
    pc = (float(f[3]), float(f[4]), float(f[5]))
    pa = arm_point(q)

    if phase == "WAIT":
        trusted = (vio_code == TRACKING) if vio_code >= 0 else True
        if trusted and still_ref is not None and t >= still_since:   # sums restart when the arm moves
            for k in range(3):
                hold_cam[k] += pc[k]
                hold_arm[k] += pa[k]
            hold_n += 1
            if (now_us() - still_since) >= HOLD_S * 1e6 and hold_n >= 10:
                anchor_cam = [v / hold_n for v in hold_cam]
                anchor_arm = [v / hold_n for v in hold_arm]
                set_phase("RUN", "anchored_%d_poses" % hold_n)
        print_row(t, seq, None, None, q)
        return

    dc = tuple(pc[k] - anchor_cam[k] for k in range(3))
    da = tuple(pa[k] - anchor_arm[k] for k in range(3))
    mc = (dc[0] ** 2 + dc[1] ** 2 + dc[2] ** 2) ** 0.5
    ma = (da[0] ** 2 + da[1] ** 2 + da[2] ** 2) ** 0.5
    gap = abs(mc - ma)
    print_row(t, seq, (mc, dc), (ma, da), q)


def print_row(t, seq, cam, armd, q):
    if cam is None:                      # not anchored yet: 4 empty camera + 4 empty arm fields
        c = ",,,"
        a = ",,,"
        g = ""
    else:
        c = "%.4f,%.4f,%.4f,%.4f" % (cam[0], cam[1][0], cam[1][1], cam[1][2])
        a = "%.4f,%.4f,%.4f,%.4f" % (armd[0], armd[1][0], armd[1][1], armd[1][2])
        g = "%.4f" % gap
    print("ROW,%d,%d,%s,%s,%s,%s,%d,%.1f,%s,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%.2f" % (
        t, seq, phase, c, a, g, 1 if led_on else 0, lux,
        "" if roller is None else roller, booth_led, q[0], q[1], q[2], q[3], q[4],
        vio_name, pose_conf))


# ---- teleop -------------------------------------------------------------------------
L_MIN = L_MAX = None
target = None
last_cmd = time.ticks_ms()
n_cmd = 0
poll = select.poll()
poll.register(sys.stdin, select.POLLIN)


def map_joint(k, raw):
    lmin, lmax, fmin, fmax = L_MIN[k], L_MAX[k], F_MIN[k], F_MAX[k]
    if IDS[k] == GRIPPER:
        if lmax == lmin:
            return goal[k]
        t = fmin + (raw - lmin) * (fmax - fmin) // (lmax - lmin)
    else:
        t = (fmin + fmax) // 2 + (raw - (lmin + lmax) // 2)
    return clamp(t, fmin, fmax)


def handle(line):
    global L_MIN, L_MAX, target, last_cmd, n_cmd
    try:
        if line.startswith("POSE,") or line.startswith("VIO,"):
            # camera data forwarded by the laptop (leader_teleop.py --mighty) instead of UART
            f = line.encode().split(b",")
            if f[0] == b"POSE" and len(f) in (10, 11):
                on_pose(f, now_us())
            elif f[0] == b"VIO" and len(f) == 6:
                on_vio(f, now_us())
        elif line.startswith("C,"):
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
        pass


# ---- main loop ------------------------------------------------------------------------
set_phase("WAIT", "boot")
ubuf = b""
last_joint = last_lux = last_report = time.ticks_ms()

while True:
    t0 = time.ticks_ms()

    while poll.poll(0):                                   # teleop commands
        handle(sys.stdin.readline().strip())
    fresh = time.ticks_diff(t0, last_cmd) < CMD_TIMEOUT_MS
    if target is not None and fresh:
        goal = [g + clamp(t - g, -STEP, STEP) for g, t in zip(goal, target)]
        arm.sync_write_word(ADDR_GOAL, IDS, goal)

    if time.ticks_diff(t0, last_joint) >= JOINT_PERIOD_MS:  # joint encoders
        last_joint = t0
        q = read_joints()
        if q is not None:
            update_still(q, joint_buf[-1][0])

    k = mighty.any()                                      # Mighty VIO poses
    if k:
        t_arr = now_us()
        ubuf += mighty.read(k)
        while b"\n" in ubuf:
            line, ubuf = ubuf.split(b"\n", 1)
            f = line.strip().split(b",")
            try:
                if f[0] == b"POSE" and len(f) in (10, 11):
                    on_pose(f, t_arr)
                elif f[0] == b"VIO" and len(f) == 6:
                    on_vio(f, t_arr)
            except ValueError:
                pass
        if len(ubuf) > 1024:
            ubuf = b""

    if lux_ok and time.ticks_diff(t0, last_lux) >= LUX_PERIOD_MS:  # light sensor
        last_lux = t0
        try:
            d = i2c.readfrom(BH, 2)
            lux = ((d[0] << 8) | d[1]) / 1.2
            print("LUX,%d,%.1f" % (now_us(), lux))
        except OSError:
            pass

    while events:                                         # booth events
        kind, t_ev, seq, val, bms, rep = events.pop(0)
        if kind == "ROLL":
            roller = val
        else:
            booth_led = val
        print("%s,%d,%d,%d,%d,%d" % (kind, t_ev, seq, val, bms, rep))

    now = now_us()                                        # VIO health and the arm LED
    age_ms = None if last_pose_t is None else (now - last_pose_t) // 1000
    if phase == "RUN" and age_ms is not None and age_ms > REANCHOR_MS:
        set_phase("WAIT", "vio_lost_%dms" % age_ms)
    lost = age_ms is None or age_ms > POSE_TIMEOUT_MS
    vio_age = None if last_vio_t is None else (now - last_vio_t) // 1000
    if vio_age is None or vio_age > VIO_STALE_MS:
        vio_bad, why = True, "vio_state_unknown"
    elif vio_code != TRACKING:
        vio_bad, why = True, "vio_" + vio_name
    else:
        vio_bad, why = False, "vio_tracking"
    # gap: after the first anchor, the LED is on whenever the comparison fails or cannot be made
    # (VIO poses stopped, or waiting for a still hold to re-anchor after a VIO loss)
    if not started:
        gap_bad, gap_why = False, "not_anchored_yet"
    elif phase != "RUN":
        gap_bad, gap_why = True, "reanchor_needed_hold_still"
    elif lost:
        gap_bad, gap_why = True, "vio_lost"
    elif gap > GAP_THRESHOLD_M:
        gap_bad, gap_why = True, "gap_%.3f" % gap
    else:
        gap_bad, gap_why = False, "gap_ok_%.3f" % gap
    if LED_MODE == "gap":
        want = gap_bad
    elif LED_MODE == "either":
        want = vio_bad or gap_bad
    elif last_vio_t is not None:
        want = vio_bad
    else:                                    # no VIO state lines (official recipe): use the gap
        want = gap_bad
    if LED_MODE == "gap" or (LED_MODE == "vio_state" and last_vio_t is None) or (LED_MODE == "either" and not vio_bad):
        why = gap_why
    if want != led_on:
        led_on = want
        arm_led.value(1 if want else 0)
        print("ARMLED,%d,%d,%s" % (now, 1 if want else 0, why))

    if phase == "RUN" and time.ticks_diff(t0, last_go) >= 1000:  # tell the booth to run its rollers
        last_go = t0
        try:
            en.send(BCAST, b"GO", False)
        except OSError:
            pass

    if time.ticks_diff(t0, last_report) >= 1000:
        state = "WAIT_CAL" if L_MIN is None else ("TELEOP" if fresh else "HOLD")
        print("%s %s cmds/s %d poses/s %d vio %s lux %.0f roller %s gap %.3f led %d" % (
            phase, state, n_cmd, n_pose, vio_name, lux, roller, gap, 1 if led_on else 0))
        n_cmd = n_pose = 0
        last_report = t0

    dt = time.ticks_diff(time.ticks_ms(), t0)
    if dt < PERIOD_MS:
        time.sleep_ms(PERIOD_MS - dt)
