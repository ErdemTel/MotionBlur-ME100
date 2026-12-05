# booth_main.py -> save on the BOOTH ESP32 as main.py
# Steps the ceiling LED strip through LEVELS, HOLD_MS each, forever, and
# broadcasts every change over ESP-NOW so the arm ESP32 can timestamp it.
#
# Message: LED,<seq>,<level %>,<booth ticks_ms at the change>,<rep>
#   rep 0 = sent right at the change (3x burst), rep 1.. = 1 s re-sends,
#   so a late-starting or packet-losing arm still learns the current level.
#
# Rollers are not touched. To reach the REPL: tap RESET, then press BOOT
# within 2 s.

import time
import network
import espnow
from machine import Pin, PWM

LEVELS = (20, 40, 60, 80, 100)   # % duty. Raised from the old 0-100 test steps.
HOLD_MS = 5000                   # time at each level
RESEND_MS = 1000                 # re-broadcast the current level this often
LED_PIN = 17
LED_FREQ = 20000                 # 20 kHz: keeps PWM flicker out of camera frames
BCAST = b"\xff" * 6

# ---- escape hatch ---------------------------------------------------------
_boot = Pin(0, Pin.IN, Pin.PULL_UP)
print("Press BOOT within 2 s to skip the LED loop...")
_t = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), _t) < 2000:
    if _boot.value() == 0:
        print("BOOT pressed - LED loop skipped, REPL is free.")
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


def send(msg):
    try:
        en.send(BCAST, msg, False)
    except OSError as e:
        print("ESP-NOW send error:", e)


seq = 0
i = 0
try:
    while True:
        level = LEVELS[i % len(LEVELS)]
        led.duty_u16(int(level * 65535 / 100))
        t_change = time.ticks_ms()          # the moment the light changed
        seq += 1
        base = "LED,%d,%d,%d," % (seq, level, t_change)
        for _ in range(3):                  # burst: broadcast has no ACK
            send(base + "0")
            time.sleep_ms(5)
        print("LED", level, "%  seq", seq)

        rep = 1
        while True:
            el = time.ticks_diff(time.ticks_ms(), t_change)
            left = HOLD_MS - el
            if left <= 0:
                break
            wait = RESEND_MS * rep - el
            if wait <= 0:
                send(base + str(rep))
                rep += 1
                continue
            time.sleep_ms(min(wait, left))
        i += 1
finally:
    led.duty_u16(0)
