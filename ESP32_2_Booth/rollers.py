"""
Roller calibration + positioning for the 3-roller booth (ESP32-S3, MicroPython).

Upload this file to the ESP32, then in the REPL:

    import rollers
    rollers.calibrate(1)          # repeat for 2 and 3
    rollers.status()
    rollers.goto({1: 0.0, 2: 0.5, 3: 1.0})   # fractions of calibrated travel

Positions are open-loop step counts (no feedback). They are saved to
calib.json on the ESP32 after every move, so they survive a reboot as long
as the rollers are not moved by hand while unpowered and no steps are skipped.
"""

import json
from machine import Pin
from time import sleep_ms, sleep_us

# Motor number: (STEP, DIR) -- same wiring as the diagram
drivers = {
    1: (Pin(5, Pin.OUT, value=0), Pin(6, Pin.OUT, value=0)),
    2: (Pin(9, Pin.OUT, value=0), Pin(10, Pin.OUT, value=0)),
    3: (Pin(11, Pin.OUT, value=0), Pin(12, Pin.OUT, value=0)),
}
UP_LEVEL = {1: 0, 2: 1, 3: 1}   # DIR level that moves each roller "up"
HALF_PERIOD_US = 1000           # 1000 us -> 500 steps/s (same speed as your test)
CALIB_FILE = "calib.json"

# pos: current position in steps (0 = calibrated minimum)
# max: step count at the calibrated maximum (None until calibrated)
state = {m: {"pos": 0, "max": None} for m in drivers}


# ---------------- persistence ----------------
def load():
    try:
        with open(CALIB_FILE) as f:
            data = json.load(f)
        for m in drivers:
            saved = data.get(str(m))
            if saved:
                state[m].update(saved)
    except (OSError, ValueError):
        pass  # no file yet, or unreadable: start uncalibrated


def save():
    with open(CALIB_FILE, "w") as f:
        json.dump({str(m): state[m] for m in drivers}, f)


# ---------------- low-level stepping ----------------
def _move(moves):
    """moves: {motor: signed_steps}. Positive = up. All motors step together."""
    active = {}
    for m, n in moves.items():
        if n == 0:
            continue
        step, direction = drivers[m]
        up = n > 0
        direction.value(UP_LEVEL[m] if up else 1 - UP_LEVEL[m])
        active[m] = [step, abs(n), 1 if up else -1]
    if not active:
        return
    sleep_ms(5)  # DIR setup time before first pulse

    try:
        while active:
            for a in active.values():
                a[0].on()
            sleep_us(HALF_PERIOD_US)
            finished = []
            for m, a in active.items():
                a[0].off()
                a[1] -= 1
                state[m]["pos"] += a[2]   # counted per pulse, so Ctrl-C keeps it accurate
                if a[1] == 0:
                    finished.append(m)
            for m in finished:
                del active[m]
            sleep_us(HALF_PERIOD_US)
    finally:
        for step, _ in drivers.values():
            step.off()
        save()


# ---------------- calibration ----------------
HELP = """
Commands:
  u [n]   jog UP n steps   (default 50)
  d [n]   jog DOWN n steps (default 50)
  z       set current position as MINIMUM (pos = 0)
  m       set current position as MAXIMUM
  t       test: go min -> max -> min
  q       quit
Procedure: jog to the minimum end -> z, jog up to the maximum end -> m, then t.
"""


def calibrate(motor):
    print("Calibrating roller", motor)
    print(HELP)
    s = state[motor]
    while True:
        try:
            parts = input("M%d pos=%d max=%s > " % (motor, s["pos"], s["max"])).split()
        except KeyboardInterrupt:
            break
        if not parts:
            continue
        cmd = parts[0].lower()
        try:
            n = int(parts[1]) if len(parts) > 1 else 50
        except ValueError:
            print("Step count must be a number")
            continue

        if cmd == "u":
            _move({motor: n})
        elif cmd == "d":
            _move({motor: -n})
        elif cmd == "z":
            s["pos"] = 0
            s["max"] = None   # old max was relative to the old zero
            save()
            print("Minimum set. Now jog UP to the maximum and press m.")
        elif cmd == "m":
            if s["pos"] <= 0:
                print("Max must be above min. Jog UP from the minimum first "
                      "(if 'u' moves the wrong way, flip UP_LEVEL for this motor).")
            else:
                s["max"] = s["pos"]
                save()
                print("Maximum set at", s["max"], "steps.")
        elif cmd == "t":
            if s["max"] is None:
                print("Set min (z) and max (m) first.")
            else:
                goto({motor: 0.0})
                sleep_ms(500)
                goto({motor: 1.0})
                sleep_ms(500)
                goto({motor: 0.0})
                print("Check the sheet is back at the same mark as before.")
        elif cmd == "q":
            break
        else:
            print(HELP)
    save()


# ---------------- normal use ----------------
def goto(targets):
    """targets: {motor: fraction 0.0..1.0}. Moves all listed rollers together."""
    moves = {}
    for m, frac in targets.items():
        mx = state[m]["max"]
        if mx is None:
            print("Roller", m, "is not calibrated; skipping")
            continue
        frac = max(0.0, min(1.0, frac))   # soft limits
        moves[m] = int(round(frac * mx)) - state[m]["pos"]
    _move(moves)


def park():
    """Send every calibrated roller to its minimum (do this before power-off)."""
    goto({m: 0.0 for m in drivers if state[m]["max"] is not None})


def all_max():
    """Send every calibrated roller to its maximum, all at the same time."""
    goto({m: 1.0 for m in drivers if state[m]["max"] is not None})


def all_min():
    """Send every calibrated roller to its minimum, all at the same time."""
    goto({m: 0.0 for m in drivers if state[m]["max"] is not None})


def status():
    for m in drivers:
        s = state[m]
        frac = "-" if not s["max"] else "%.2f" % (s["pos"] / s["max"])
        print("Roller %d: pos=%d max=%s fraction=%s" % (m, s["pos"], s["max"], frac))


load()
