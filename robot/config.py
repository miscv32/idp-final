# Time (in seconds) to debounce detecting nodes.
# Prevents repeatedly detecting a single junction as more than one.
JUNCTION_DEBOUNCE_TIME = 500
# Time (in seconds) to reverse after picking up a reel
DEAD_REVERSE_TIME = 550

# Time (in seconds) to ignore sensor inputs whilst turning 180deg
# after picking up a reel
FLIP_DETECTION_TIME = 1000
# Number of samples to use in moving average of each wheel speed.
SPEED_MOVING_AVERAGE_SAMPLES = 1

# Time to turn before trying to detect line being turned onto
# Prevents miscellaneously detecting the wrong line
MIN_TURN_TIME = 300
# Time to move straight to align wheels with junction
TURN_STRAIGHT_TIME = 350

# Time to move straight to align wheels with junction
PARK_STRAIGHT_TIME = 500
# Time to turn into bay
PARK_TURN_TIME = 1100
# Time to move into bay
PARK_TIME = 1700
# TODO: PARK_STRAIGHT_TIME at least should be same as TURN_STRAIGHT_TIME


# Speeds for going straight and in reverse
STRAIGHT_SPEED = 0.9
REVERSE_STRAIGHT_SPEED = -0.7

# Inner and outer wheel speeds for turning
TURN_INNER_SPEED = -1.0
TURN_OUTER_SPEED = 1.0

# Default realign wheel speed before PID correction is added
REALIGN_MIN_SPEED = 0.3

# Wheel speed for flipping
FLIP_SPEED = 1

# Amount to adjust flip speed by on one wheel to slightly reverse during flip
FLIP_REVERSE_ADJUST = 0

# PID constants
P_GAIN = 1
I_GAIN = 0.0
D_GAIN = 0.05

# Starting state
START_POS = 12
START_DIR = 2

# Levels to set grabber to different states
OPEN_GRABBER = 8.4
CLOSE_GRABBER = 7
RAISE_GRABBER = 5.4
LOWER_GRABBER = 4.5

# Time to sleep between grabber movements
GRABBER_SLEEP_TIME = 0.5

# Time to continue attempting to pick up reels before giving up and parking
GIVE_UP_TIME = 330 * 1000  # ms = 5 minutes 30 seconds


# ADC Voltage thresholds for detecting resistivity
# TODO: Check these are correct
THRESHOLD_100_OHMS = 0.1
THRESHOLD_1K_OHMS = 0.7
THRESHOLD_10K_OHMS = 1.5
THRESHOLD_100K_OHMS = 1.9

TOF_THRESHOLD = 270
