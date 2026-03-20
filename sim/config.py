import math
# Sensor layout configurations
# Offsets (x, y) are given in robot's local frame (forward = -y)
from map import Map


SENSOR_CONFIGS = {
    "wide_front": [
        (i * 0.5, j * 0.5) for (i, j) in [(-26, -40), (-8, -40), (8, -40), (26, -40)]
    ],
    "narrow_front": [
        (i * 0.5, j * 0.5) for (i, j) in [(-18, -44), (-6, -44), (6, -44), (18, -44)]
    ],
    "diamond": [
        (i * 0.5, j * 0.5) for (i, j) in [(0, -30), (-42, -30), (42, -30), (0, 20)]
    ],
    "front": [(-5, -18), (-2, -18), (2, -18), (5, -18)],
}

ROBOT_RADIUS = 20  # pixels
WHEELBASE = 15  # pixels
V_MAX = 80 * 0.5  # pixels per second

# collision detection: number of points to sample around robot perimeter
COLLISION_SAMPLES = 16

DEFAULT_SENSOR_CONFIG = "diamond"

PANEL_WIDTH = 250
FPS = 60

# noise
L_BIAS = 0
R_BIAS = 0
RANDOM_SEED: int | None = None
NOISE_AMPLITUDE = 0.05

R = 100
THETA = 12.5 * (math.pi / 180)
START_NODE = 2
START_POS = (390, 120)  # None
START_DIR = 2
