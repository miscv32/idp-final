# ============================================================
#  gpio_toggle_test.py  —  GPIO Pin Toggle Test
#  Hardware  : Raspberry Pi Pico W
#  Language  : MicroPython
#
#  Toggles GP12 between HIGH (1) and LOW (0) at 0.5 Hz.
#  0.5 Hz = one full cycle every 2 seconds
#         = 1 second HIGH, then 1 second LOW, repeat.
#
#  WIRING (optional — to observe output visually):
#    GP12 (Pin 16)  →  Anode of LED  →  220Ω resistor  →  GND
# ============================================================

import machine
import utime

# ── Constants ────────────────────────────────────────────────
GPIO_PIN    = 12       # GP12, physical Pin 16 on the Pico W

FREQUENCY   = 0.5     # Target toggle frequency in Hz (0.5 Hz = 1 full cycle per 2s)

# At 0.5 Hz, the period is 2 seconds (1 / 0.5 = 2.0 s).
# The pin stays HIGH for half the period, then LOW for half.
HALF_PERIOD_MS = int((1 / FREQUENCY) / 2 * 1000)   # = 1000 ms (1 second)


# ── Pin Setup ─────────────────────────────────────────────────
# Configure GP12 as a digital output, starting LOW.
pin = machine.Pin(GPIO_PIN, machine.Pin.OUT)
pin.value(0)   # Ensure pin starts LOW on boot


# ── Main Loop ────────────────────────────────────────────────
print(f"Toggling GP{GPIO_PIN} at {FREQUENCY} Hz")
print(f"HIGH for {HALF_PERIOD_MS} ms, LOW for {HALF_PERIOD_MS} ms")
print("Press CTRL+C to stop.\n")

try:
    while True:
        pin.value(1)                        # Set pin HIGH
        print(f"GP{GPIO_PIN} → HIGH (1)")
        utime.sleep_ms(HALF_PERIOD_MS)      # Hold HIGH for 1 second

        pin.value(0)                        # Set pin LOW
        print(f"GP{GPIO_PIN} → LOW  (0)")
        utime.sleep_ms(HALF_PERIOD_MS)      # Hold LOW for 1 second

except KeyboardInterrupt:
    pin.value(0)                            # Safe: drive pin LOW on exit
    print(f"\nStopped. GP{GPIO_PIN} set LOW.")