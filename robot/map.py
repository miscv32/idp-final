# `layout` is an adjacency list representing the table layout as a graph
# We assigned each junction on the table an integer node ID, `node_id_from` which are the keys of `layout`
# The values of `layout` are lists of tuples (node_id_to, direction) where:
# - node_id_to is the node at the end of the edge node_id_from -> node_id_to
# - direction is the physical direction of the edge node_id_from -> node_id_to.
# - the mapping from direction to the actual vector is as follows:
# - - 0 => j,
# - - 1 => i,
# - - 2 => -j,
# - - 3 => -i,
layout = {
    # start and reels
    0: [(5, 2)],
    1: [(6, 2)],
    2: [(7, 2)],
    3: [(8, 2)],
    4: [(9, 2)],
    5: [(0, 0), (6, 1), (13, 2)],
    6: [(1, 0), (5, 3), (7, 1)],
    7: [(2, 0), (6, 3), (8, 1)],
    8: [(3, 0), (7, 3), (9, 1)],
    9: [(4, 0), (8, 3), (20, 2)],
    # junction at top of ramp
    10: [(11, 1), (16, 2)],
    11: [(10, 3), (12, 1), (66, 2)],
    12: [(11, 3), (17, 2)],
    # loading bays
    13: [(5, 0), (14, 1), (21, 2)],
    14: [(13, 3)],
    15: [(16, 1)],
    16: [(10, 0), (15, 3), (24, 2)],
    17: [(12, 0), (18, 1), (25, 2)],
    18: [(17, 3)],
    19: [(20, 1)],
    20: [(9, 0), (19, 3), (28, 2)],
    21: [(13, 0), (22, 1), (29, 2)],
    22: [(21, 3)],
    23: [(24, 1)],
    24: [(16, 0), (23, 3), (32, 2)],
    25: [(17, 0), (26, 1), (33, 2)],
    26: [(25, 3)],
    27: [(28, 1)],
    28: [(20, 0), (27, 3), (36, 2)],
    29: [(21, 0), (30, 1), (37, 2)],
    30: [(29, 3)],
    31: [(32, 1)],
    32: [(24, 0), (31, 3), (40, 2)],
    33: [(25, 0), (34, 1), (41, 2)],
    34: [(33, 3)],
    35: [(36, 1)],
    36: [(28, 0), (35, 3), (44, 2)],
    37: [(29, 0), (38, 1), (45, 2)],
    38: [(37, 3)],
    39: [(40, 1)],
    40: [(32, 0), (39, 3), (48, 2)],
    41: [(33, 0), (42, 1), (49, 2)],
    42: [(41, 3)],
    43: [(44, 1)],
    44: [(36, 0), (43, 3), (52, 2)],
    45: [(37, 0), (46, 1), (53, 2)],
    46: [(45, 3)],
    47: [(48, 1)],
    48: [(40, 0), (47, 3), (56, 2)],
    49: [(41, 0), (50, 1), (57, 2)],
    50: [(49, 3)],
    51: [(52, 1)],
    52: [(44, 0), (51, 3), (60, 2)],
    53: [(45, 0), (54, 1), (63, 2)],
    54: [(53, 3)],
    55: [(56, 1)],
    56: [(48, 0), (55, 3), (61, 2)],
    57: [(49, 0), (58, 1), (62, 2)],
    58: [(57, 3)],
    59: [(60, 1)],
    60: [(52, 0), (59, 3), (64, 2)],
    # end of upper loading bays
    61: [(56, 0)],
    62: [(57, 0)],
    # loading bay exit markers
    63: [(53, 0), (65, 2)],
    64: [(60, 0), (67, 2)],
    68: [
        (63, 1)
    ],  # note that 68, 69, 70, and 71 should not be reached during normal pathfinding and are intentionally unidirectionally connected to 63/64
    69: [(63, 3)],
    70: [(64, 1)],
    71: [(64, 3)],
    # junction at bottom of ramp
    65: [(63, 0), (66, 1)],
    66: [(11, 0), (65, 3), (67, 1)],
    67: [(64, 0), (66, 3)],
}

# Nodes representing spines
SPINES = [
    # From robot's starting perspective
    # lower left (first spines)
    20,
    28,
    36,
    44,
    52,
    60,
    # upper left (second spines)
    17,
    25,
    33,
    41,
    49,
    57,
    # upper right (third spines)
    16,
    24,
    32,
    40,
    48,
    56,
    # lower right (fourth spines)
    53,
    45,
    37,
    29,
    21,
    13,
]

# Nodes representing ribs
RIBS = [
    # From robot's starting perspective
    # lower left (first ribs)
    19,
    27,
    35,
    43,
    51,
    59,
    # upper left (second ribs)
    18,
    26,
    34,
    42,
    50,
    58,
    # upper right (third ribs)
    15,
    23,
    31,
    39,
    47,
    55,
    # lower right (fourth ribs)
    14,
    22,
    30,
    38,
    46,
    54,
]

# Nodes representing each depot
DEPOT_NODES = {"red": 0, "yellow": 1, "green": 3, "blue": 4}

# Nodes that are on the raised part of the table
UPSTAIRS = {
    10,
    11,
    12,
    15,
    16,
    17,
    18,
    23,
    24,
    25,
    26,
    31,
    32,
    33,
    34,
    49,
    40,
    41,
    42,
    47,
    48,
    49,
    50,
    55,
    56,
    57,
    58,
    61,
    62,
}


def adjacent_rib(spine):
    """
    Takes the node of a spine and returns the corresponding rib.
    """
    return next((node[0] for node in layout[spine] if node[0] in RIBS))
