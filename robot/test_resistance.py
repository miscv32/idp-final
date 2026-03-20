# ============================================================
#  adc2_read_test.py  —  ADC2 Pin Voltage Reader
#  Hardware  : Raspberry Pi Pico W
#  Language  : MicroPython
#
#  Reads the analog voltage on ADC2 (GP28, Pin 34) and prints
#  the corresponding voltage between 0.0 V and 3.3 V.
#
#  WIRING:
#    Signal source  →  GP28 / ADC2 (Pin 34)
#    Signal GND     →  GND         (Pin 33)  ← use the adjacent GND
# ============================================================

import machine
import utime

# ── Constants ────────────────────────────────────────────────
ADC_PIN         = 28       # GP28 = ADC2 on the Pico W

ADC_MAX_RAW     = 65535    # MicroPython's read_u16() scales to 16-bit (0–65535)
VOLTAGE_MAX     = 3.3      # Pico W ADC reference voltage (3.3 V)

SAMPLE_COUNT    = 5        # Readings to average per print — reduces noise
SAMPLE_DELAY_MS = 2        # Delay between samples within one average (ms)
READ_DELAY_MS   = 500      # Delay between printed readings (ms)


# ── ADC Setup ────────────────────────────────────────────────
# ADC2 corresponds to GP28 on the Pico W.
# The three ADC-capable pins are: GP26 = ADC0, GP27 = ADC1, GP28 = ADC2.
adc = machine.ADC(ADC_PIN)


# ── Helper Functions ─────────────────────────────────────────

def read_averaged_adc(samples=SAMPLE_COUNT):
    """
    Take multiple raw ADC readings and return the average.
    Averaging reduces electrical noise on the analog line.

    :return: Averaged raw ADC value (int, 0–65535).
    """
    total = 0
    for _ in range(samples):
        total += adc.read_u16()          # read_u16() returns 0–65535
        utime.sleep_ms(SAMPLE_DELAY_MS)
    return total // samples


def raw_to_voltage(raw):
    """
    Convert a raw 16-bit ADC reading to voltage in volts.

    Formula: voltage = raw × VOLTAGE_MAX / ADC_MAX_RAW

    :param raw: Raw ADC value (0–65535).
    :return: Voltage in volts (float, 0.0–3.3).
    """
    return raw * VOLTAGE_MAX / ADC_MAX_RAW


# ── Main Loop ────────────────────────────────────────────────
print("--- ADC2 (GP28) Voltage Reader ---")
print(f"Range : 0.0 V – {VOLTAGE_MAX} V  |  Averaging {SAMPLE_COUNT} samples")
print("Press CTRL+C to stop.\n")

try:
    while True:
        raw     = read_averaged_adc()        # Get averaged raw ADC value
        voltage = raw_to_voltage(raw)        # Convert to volts

        print(f"ADC2 → {voltage:.4f} V  |  Raw: {raw}")

        utime.sleep_ms(READ_DELAY_MS)        # Wait before next reading

except KeyboardInterrupt:
    print("\nStopped.")