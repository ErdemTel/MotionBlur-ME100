# booth_main.py -> save on the BOOTH ESP32 as main.py (next to rollers.py and calib.json)
#  * ceiling LED: steps through LEVELS, LED_HOLD_MS each, forever (unchanged schedule)
#  * roller 1 (ACTIVE_ROLLERS): at boot it goes to its minimum, then (after GO, or ROLL_START_MS) it cycles
#        stationary ROLL_PAUSE_MS -> all up ROLL_STEPS -> stationary -> all down ROLL_STEPS -> ...
#    Rollers 2 and 3 never move. Stepping runs between LED checks, so neither waits.
#  * every LED change and every roller start/stop is broadcast over ESP-NOW:
#        LED,<seq>,<level %>,<booth ms>,<rep>
#        ROLL,<seq>,<1 moving up | -1 moving down | 0 stationary>,<booth ms>,<rep>
#    rep 0 = sent at the change (3x burst), rep 1.. = re-sent every second.
# The booth does not timestamp anything for the dataset: the arm ESP32 stamps each
# message on arrival, on its own clock.
# REPL: tap RESET, then press BOOT within 2 s.

import time
import network
import espnow
from machine import Pin, PWM
import rollers

LEVELS = (20, 40, 60, 80, 100)   # ceiling LED duty, %
LED_HOLD_MS = 5000
ROLL_STEPS = 5000                # microsteps up, then the same down
ROLL_PAUSE_MS = 10000            # stationary time before each move
WAIT_FOR_GO = True               # True: wait for GO from the arm (sent once it anchors); False: start ROLL_START_MS after boot
ROLL_START_MS = 30000
RESEND_MS = 1000
LED_PIN = 17
LED_FREQ = 20000
BCAST = b"\xff" * 6

# ---- escape hatch -----------------------------------------------------------------
_boot = Pin(0, Pin.IN, Pin.PULL_UP)
print("Press BOOT within 2 s to skip...")
_t = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), _t) < 2000:
    if _boot.value() == 0:
        print("BOOT pressed - skipped, REPL is free.")
        raise SystemExit
    time.sleep_ms(20)

led = PWM(Pin(LED_PIN), freq=LED_FREQ, duty_u16=0)
sta = network.WLAN(network.STA_IF)
sta.active(True)
try:
    sta.disconnect()
except OSError:
    pass
en = espnow.ESPNow()
en.active(True)
en.add_peer(BCAST)

ACTIVE_ROLLERS = (1,)            # rollers that run the schedule; any left out never move
MOTORS = [m for m in ACTIVE_ROLLERS if rollers.state[m]["max"] is not None]
for m in ACTIVE_ROLLERS:
    mx = rollers.state[m]["max"]
    if mx is None:
        print("WARN: roller", m, "not calibrated - it will not move")
    elif mx < ROLL_STEPS:
        print("WARN: roller", m, "max is", mx, "steps; it will stop there, not at", ROLL_STEPS)


def send(msg):
    try:
        en.send(BCAST, msg, False)
    except OSError:
        pass


class Event:
    """One broadcast stream (LED or ROLL): burst at each change, re-send every second."""

    def __init__(self, kind):
        self.kind, self.seq, self.value, self.t, self.rep = kind, 0, None, 0, 0

    def change(self, value):
        self.seq += 1
        self.value, self.t, self.rep = value, time.ticks_ms(), 1
        msg = "%s,%d,%d,%d,0" % (self.kind, self.seq, value, self.t)
        for _ in range(3):
            send(msg)
        label = value
        if self.kind == "ROLL":
            label = {1: "moving up", -1: "moving down", 0: "stationary"}[value]
        print(self.kind, label, "seq", self.seq, "at booth ms", self.t)

    def service(self, now):
        if self.value is not None and time.ticks_diff(now, self.t) >= RESEND_MS * self.rep:
            send("%s,%d,%d,%d,%d" % (self.kind, self.seq, self.value, self.t, self.rep))
            self.rep += 1


led_ev = Event("LED")
roll_ev = Event("ROLL")
led_i = 0
go = False                       # set by GO from the arm, or by ROLL_START_MS when WAIT_FOR_GO is False
t_boot = time.ticks_ms()


def set_led(i):
    level = LEVELS[i % len(LEVELS)]
    led.duty_u16(int(level * 65535 / 100))
    led_ev.change(level)


def service():
    """LED schedule, re-sends and GO listening. Called between step pulses too."""
    global led_i, go
    now = time.ticks_ms()
    if time.ticks_diff(now, led_ev.t) >= LED_HOLD_MS:
        led_i += 1
        set_led(led_i)
    led_ev.service(now)
    roll_ev.service(now)
    if not go:
        mac, msg = en.irecv(0)
        while mac is not None:
            if bytes(msg) == b"GO":
                go = True
                print("GO received - starting the roller cycle")
                break
            mac, msg = en.irecv(0)
        if not WAIT_FOR_GO and time.ticks_diff(now, t_boot) >= ROLL_START_MS:
            go = True


def move_all(delta=None, to_min=False):
    """Move every calibrated roller together by delta steps (clamped to 0..max)."""
    moves = {}
    for m in MOTORS:
        s = rollers.state[m]
        target = 0 if to_min else clamp(s["pos"] + delta, 0, s["max"])
        if target != s["pos"]:
            moves[m] = target - s["pos"]
    if not moves:
        return
    active = {}
    for m, n in moves.items():
        step, direction = rollers.drivers[m]
        direction.value(rollers.UP_LEVEL[m] if n > 0 else 1 - rollers.UP_LEVEL[m])
        active[m] = [step, abs(n), 1 if n > 0 else -1]
    roll_ev.change(-1 if to_min or delta < 0 else 1)   # 1 = moving up, -1 = moving down
    time.sleep_ms(5)                      # DIR setup time
    half = rollers.HALF_PERIOD_US
    try:
        while active:
            for a in active.values():
                a[0].on()
            time.sleep_us(half)
            done = []
            for m, a in active.items():
                a[0].off()
                a[1] -= 1
                rollers.state[m]["pos"] += a[2]
                if a[1] == 0:
                    done.append(m)
            for m in done:
                del active[m]
            service()
            time.sleep_us(half)
    finally:
        for step, _ in rollers.drivers.values():
            step.off()
        rollers.save()
        roll_ev.change(0)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ---- run ----------------------------------------------------------------------------
set_led(led_i)
roll_ev.change(0)
move_all(to_min=True)                     # active rollers start at their minimum
print("Rollers at minimum:", [rollers.state[m]["pos"] for m in MOTORS])
print("Waiting for GO from the arm ESP32..." if WAIT_FOR_GO else "Roller cycle starts soon")

direction = 1
pause_start = None
try:
    while True:
        service()
        if go:
            now = time.ticks_ms()
            if pause_start is None:
                pause_start = now
            elif time.ticks_diff(now, pause_start) >= ROLL_PAUSE_MS:
                move_all(direction * ROLL_STEPS)
                direction = -direction
                pause_start = time.ticks_ms()
        time.sleep_ms(5)
finally:
    led.duty_u16(0)
