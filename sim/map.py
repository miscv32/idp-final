from typing import Dict, List, Literal, Tuple

import pygame

import random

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
layout: Dict[int, List[Tuple[int, Literal[0, 1, 2, 3]]]] = {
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
    68: [(63, 1)], # note that 68, 69, 70, and 71 should not be reached during normal pathfinding and are intentionally unidirectionally connected to 63/64
    69: [(63, 3)],
    70: [(64, 1)],
    71: [(64, 3)],
    # junction at bottom of ramp
    65: [(63, 0), (66, 1)],
    66: [(11, 0), (65, 3), (67, 1)],
    67: [(64, 0), (66, 3)],
    # parking bay for bot
    # note that 72, 73, 74, and 75 should not be reached during normal pathfinding and are intentionally unidirectionally connected
    72: [(2, 1)],
    73: [(2, 3)],
    74: [(72, 2), (75, 1)],
    75: [(73, 2)]
}

same_j_level = [ # list of nodes with same j component - note that they are not necessarily all connected if they have the same j component
    [74, 75],
    list(range(0, 5)) + [72, 73],
    list(range(5, 10)),
    list(range(10, 13)),
    list(range(13, 21)),
    list(range(21, 29)),
    list(range(29, 37)),
    list(range(37, 45)),
    list(range(45, 53)),
    list(range(53, 61)),
    list(range(61, 63)),
    list(range(63, 65)) + list(range(68, 72)),
    list(range(65, 68)),
]

same_i_level = [ # list of nodes with same i component - note that they are not necessarily all connected if they have the same i component
    [68],
    [0, 5, 13, 21, 29, 37, 45, 53, 63, 65],
    [14, 22, 30, 38, 46, 54, 69],
    [1, 6],
    [15, 23, 31, 39, 47, 55],
    [10, 16, 24, 32, 40, 48, 56, 61],
    [72, 74],
    [11, 66, 2, 7],
    [73, 75],
    [12, 17, 25, 33, 41, 49, 57, 62],
    [18, 26, 34, 42, 50, 58],
    [3, 8],
    [19, 27, 35, 43, 51, 59, 70],
    [4, 9, 20, 28, 36, 44, 52, 60, 64, 67],
    [71],
]


class Map:
    # real dimensions: 25mm wide lines to 2100mm maximum line length
    # longest length on map is 21 cells, so 1 cell = 100 mm => road width needs to be 1/4 of a cell
    CELL = 20  # pixels per grid cell (spacing)
    ROAD_WIDTH = 5  # actual road thickness
    MARGIN = 100  # extra space at map edges

    BLACK = (0, 0, 0) # areas of the map that are not road
    WHITE = (255, 255, 255) # road
    RED = (255, 0, 0) # nodes
    GREEN = (0, 255, 0) # boxes

    def __init__(self):
        self.node_to_i = {n: gi for gi, grp in enumerate(same_i_level) for n in grp}
        self.node_to_j = {n: gi for gi, grp in enumerate(same_j_level) for n in grp}

        self.num_i = len(same_i_level)
        self.num_j = len(same_j_level)

        self.grid_cols = 2 * self.num_i - 1
        self.grid_rows = 2 * self.num_j - 1

        self.width = self.grid_cols * self.CELL + 2 * self.MARGIN
        self.height = self.grid_rows * self.CELL + 2 * self.MARGIN

        self.surface = None

        nodes_possibly_containing_boxes = [14, 22, 30, 38, 46, 54, 15, 23, 31, 39, 47, 55, 18, 26, 34, 42, 50, 58, 19, 27, 35, 43, 51, 59,]
        self.nodes_containing_boxes = random.sample(nodes_possibly_containing_boxes, 4) # TODO remove this in physical robot.
        # NOTE: index 0 = red, 1 = yellow, 2 = green, 3 = blue
        self.box_coords = [self.get_node_position(node) for node in self.nodes_containing_boxes] # NOTE this must be before _generate()
        self.depot_nodes = [0,1,3,4] # index 0 = red, 1 = yellow, 2 = green, 3 = blue 
        self.deposited_box = [0, 0, 0, 0] # 0 - in original position, 1 - in transit/deposited incorrectly, 2 - deposited correctly
        self._generate()


    def _cell_center(self, gx, gy):
        """Returns the world (absolute) coordinates of the centre of the cell at grid position (gx, gy)"""
        cx = self.MARGIN + gx * self.CELL + self.CELL // 2
        cy = self.MARGIN + gy * self.CELL + self.CELL // 2
        return cx, cy

    def _cell_rect(self, gx, gy):
        """Returns the bounding rectangle of the cell at grid position (gx, gy)"""
        cx, cy = self._cell_center(gx, gy)
        half = self.ROAD_WIDTH // 2
        return pygame.Rect(cx - half, cy - half, self.ROAD_WIDTH, self.ROAD_WIDTH)

    def _fill_corridor(self, gx_start, gy_start, gx_end, gy_end):
        """Surface generation: fill a corridor between two grid cells with a centered road."""
        cx1, cy1 = self._cell_center(gx_start, gy_start)
        cx2, cy2 = self._cell_center(gx_end, gy_end)
        half = self.ROAD_WIDTH // 2

        if gx_start == gx_end:
            # vertical
            y_min = min(cy1, cy2) - half
            y_max = max(cy1, cy2) + half
            rect = pygame.Rect(cx1 - half, y_min, self.ROAD_WIDTH, y_max - y_min)
            pygame.draw.rect(self.surface, self.WHITE, rect)
        elif gy_start == gy_end:
            # horizontal
            x_min = min(cx1, cx2) - half
            x_max = max(cx1, cx2) + half
            rect = pygame.Rect(x_min, cy1 - half, x_max - x_min, self.ROAD_WIDTH)
            pygame.draw.rect(self.surface, self.WHITE, rect)

    def _generate(self):
        """Generate the pygame surface representing the map"""
        self.surface = pygame.Surface((self.width, self.height))
        self.surface.fill(self.BLACK)

        seen = set()
        for a, nbrs in layout.items():
            for b, d in nbrs:
                pair = (min(a, b), max(a, b))
                if pair in seen:
                    continue
                seen.add(pair)

                gx_a, gy_a = 2 * self.node_to_i[a], 2 * self.node_to_j[a]
                gx_b, gy_b = 2 * self.node_to_i[b], 2 * self.node_to_j[b]

                self._fill_corridor(gx_a, gy_a, gx_b, gy_b)

        font = pygame.font.Font(None, 16)
        for n in layout:
            ci = self.node_to_i.get(n)
            cj = self.node_to_j.get(n)
            if ci is None or cj is None:
                continue
            rect = self._cell_rect(2 * ci, 2 * cj)
            if self.get_node_position(n) in self.box_coords:
                pygame.draw.rect(self.surface, self.GREEN, rect)
            else:
                pygame.draw.rect(self.surface, self.RED, rect)

            label = font.render(str(n), True, self.WHITE)
            label_rect = label.get_rect(center=rect.center)
            self.surface.blit(label, label_rect)

    def is_track(self, x: float, y: float) -> bool:
        """Returns True if the pixel at world coordinate `(x, y)` is on the track, and False otherwise"""
        ix, iy = int(x), int(y)
        if ix < 0 or iy < 0 or ix >= self.width or iy >= self.height:
            return False

        color = self.surface.get_at((ix, iy))
        return color[0] > 200 or color[1] > 200 or color[2] > 200

    def get_node_position(self, node_id: int) -> tuple[float, float] | None:
        """Returns the centre position of a node with id `node_id` in world coordinates."""
        ci = self.node_to_i.get(node_id)
        cj = self.node_to_j.get(node_id)
        if ci is None or cj is None:
            return None
        rect = self._cell_rect(2 * ci, 2 * cj)
        return (rect.centerx, rect.centery)

    def render(self, screen: pygame.Surface, offset: tuple[int, int] = (0, 0)):
        """Render the generated map surface to the screen"""
        screen.blit(self.surface, offset)
