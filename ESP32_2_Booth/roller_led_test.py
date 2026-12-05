from machine import Pin, PWM
from time import sleep_ms

# ---------------- Motors ----------------
# Motor number: (STEP, DIR)
drivers = {
    1: (Pin(5, Pin.OUT, value=0), Pin(6, Pin.OUT, value=0)),
    2: (Pin(9, Pin.OUT, value=0), Pin(10, Pin.OUT, value=0)),
    3: (Pin(11, Pin.OUT, value=0), Pin(12, Pin.OUT, value=0)),
}
UP_LEVEL = {1: 0, 2: 1, 3: 1}
PULSES = 100
HALF_PERIOD_MS = 1

# ---------------- LED (XY-MOS on GPIO17) ----------------
LED_PIN = 17
LED_FREQ = 20000          # 20 kHz: keeps PWM flicker out of camera frames
led = PWM(Pin(LED_PIN), freq=LED_FREQ, duty_u16=0)

LED_LEVELS = (0, 10, 25, 50, 75, 100)   # percent brightness for step test
LED_HOLD_MS = 1500                       # time at each step level
RAMP_STEP_MS = 20                        # ramp speed (lower = faster)


def led_set(percent):
    percent = max(0, min(100, percent))
    led.duty_u16(int(percent * 65535 / 100))


def jog(motors, up):
    steps = []
    for motor in motors:
        step, direction = drivers[motor]
        direction.value(UP_LEVEL[motor] if up else 1 - UP_LEVEL[motor])
        steps.append(step)
    sleep_ms(5)

    try:
        for _ in range(PULSES):
            for step in steps:
                step.on()
            sleep_ms(HALF_PERIOD_MS)
            for step in steps:
                step.off()
            sleep_ms(HALF_PERIOD_MS)
    finally:
        for step in steps:
            step.off()


def led_test():
    # 1) Discrete levels: the ones you'd use in SLAM trials
    for level in LED_LEVELS:
        print("LED", level, "%")
        led_set(level)
        sleep_ms(LED_HOLD_MS)

    # 2) Smooth ramp up and down: checks for dead zones / flicker
    print("LED ramp up")
    for level in range(0, 101):
        led_set(level)
        sleep_ms(RAMP_STEP_MS)
    print("LED ramp down")
    for level in range(100, -1, -1):
        led_set(level)
        sleep_ms(RAMP_STEP_MS)

    led_set(0)


groups = (
    ("Motor 1", (1,)),
    ("Motor 2", (2,)),
    ("Motor 3", (3,)),
    ("All three", (1, 2, 3)),
)

try:
    for label, motors in groups:
        print(label, "UP")
        jog(motors, True)
        sleep_ms(1000)
        print(label, "DOWN")
        jog(motors, False)
        sleep_ms(1000)

    print("LED test")
    led_test()

    # 3) Combined: LED at 50% while all rollers move
    #    (checks that motor load doesn't make the LED flicker or sag)
    print("Combined: LED 50% + all three rollers")
    led_set(50)
    jog((1, 2, 3), True)
    sleep_ms(500)
    jog((1, 2, 3), False)
    sleep_ms(500)

finally:
    led_set(0)
    led.deinit()
    for step, direction in drivers.values():
        step.off()

print("Test complete")
