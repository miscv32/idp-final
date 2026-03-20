# ============================================================
#  urm09_analog_test.py  —  Test script for DFRobot URM09
#                           Ultrasonic Sensor (Gravity Analog)
#  Sensor SKU : SEN0307  (3-pin analog version, V1.0)
#  Hardware   : Raspberry Pi Pico W
#  Language   : MicroPython
#
#  WIRING:
#    URM09  VCC (Red)   →  3V3 (Pin 36)
#    URM09  GND (Black) →  GND (Pin 38)
#    URM09  A   (Blue)  →  GP26 / ADC0 (Pin 31)
#
#  HOW IT WORKS:
#    The sensor outputs an analog voltage on pin "A" that
#    scales linearly with distance. No I2C or registers needed.
#    The Pico W reads this voltage with its 12-bit ADC (0–65535)
#    and converts it to centimetres.
# ============================================================

import machine
import utime

# ── Constants ────────────────────────────────────────────────
ADC_PIN         = 26       # GP26 = ADC0 — connect sensor "A" pin here

MAX_RANGE_CM    = 520      # Sensor's maximum measurable value (cm)
                           # Slightly beyond the 500 cm effective range,
                           # as specified in the SEN0307 datasheet

ADC_RESOLUTION  = 65535    # Pico W ADC is 12-bit, so max raw value = 65535
                           # (MicroPython scales all ADC reads to 16-bit: 0–65535)

MIN_RANGE_CM    = 2        # Sensor reliable minimum range (cm)

SAMPLE_COUNT    = 5        # Number of ADC samples to average per reading
                           # Averaging reduces noise on the analog signal

SAMPLE_DELAY_MS = 2        # Short delay between each sample in the average (ms)
READ_DELAY_MS   = 500      # Delay between full distance readings (ms)


# ── ADC Setup ────────────────────────────────────────────────
# GP26 is one of three ADC-capable pins on the Pico W (GP26, GP27, GP28).
adc = machine.ADC(ADC_PIN)


# ── Helper Functions ─────────────────────────────────────────

def read_averaged_adc(samples=SAMPLE_COUNT):
    """
    Take multiple ADC readings and return the average.
    Averaging smooths out electrical noise on the analog line.

    :param samples: Number of readings to average.
    :return: Averaged raw ADC value (int, 0–65535).
    """
    total = 0
    for _ in range(samples):
        total += adc.read_u16()          # read_u16() returns 0–65535
        utime.sleep_ms(SAMPLE_DELAY_MS)
    return total // samples


def adc_to_distance_cm(raw_adc):
    """
    Convert a raw ADC value to distance in centimetres.

    Formula (from DFRobot SEN0307 datasheet, adapted for Pico W 12-bit ADC):
        distance_cm = raw_adc × MAX_RANGE_CM / ADC_RESOLUTION

    :param raw_adc: Raw ADC value (0–65535).
    :return: Distance in centimetres (float).
    """
    return raw_adc * MAX_RANGE_CM / ADC_RESOLUTION


# ── Main Loop ────────────────────────────────────────────────
print("--- URM09 Analog Ultrasonic Sensor Test (SEN0307) ---")
print(f"ADC Pin : GP{ADC_PIN} | Averaging {SAMPLE_COUNT} samples per reading")
print("Press CTRL+C to stop.\n")

try:
    while True:
        raw   = read_averaged_adc()                  # Average ADC reading
        dist  = adc_to_distance_cm(raw)              # Convert to cm

        # ── Validate and display the reading ─────────────────
        if dist < MIN_RANGE_CM:
            # Object is too close — below the sensor's blind zone
            print(f"Distance : {dist:.1f} cm  ⚠ Below minimum range ({MIN_RANGE_CM} cm)")

        elif dist > 500:
            # Beyond the reliable effective range of 500 cm
            print(f"Distance : {dist:.1f} cm  ⚠ Above effective range (500 cm)")

        else:
            # Normal, valid reading
            print(f"Distance : {dist:.1f} cm  |  Raw ADC: {raw}")

        utime.sleep_ms(READ_DELAY_MS)       # Wait before next reading

except KeyboardInterrupt:
    print("\nTest stopped.")