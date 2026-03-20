from controllers.front_controller import State, FrontController
from map import layout
import utils
from controllers.movement_states import Turn, Straight


class ShortestPath(State):
    """
    Calculate shortest path to goal node and go there
    """

    def __init__(self, goal_node):
        self.goal_node = goal_node

    def run(self, controller: FrontController):
        nodes = controller.shortest_path_to(self.goal_node)
        return [MoveToAdjacentNode(node) for node in nodes]


class MoveToAdjacentNode(State):
    """
    Takes an adjacent_node to the robot's current position and goes there
    """

    def __init__(self, adjacent_node):
        self.adjacent_node = adjacent_node

    def run(self, controller: FrontController):
        # Get the cardinal direction of the next node relative to the robot.
        direction_of_next_node = next(
            (
                direction
                for (node, direction) in layout[controller.position]
                if node == self.adjacent_node
            )
        )

        # Set direction to turn (left, right or straight)
        if controller.direction == direction_of_next_node:
            direction_to_turn = "straight"
        elif controller.direction + 1 == direction_of_next_node or (
            controller.direction == 3 and direction_of_next_node == 0
        ):
            direction_to_turn = "right"
        else:
            direction_to_turn = "left"

        sensor_data = controller.sensor_data()
        utils.log(
            controller.position,
            self.adjacent_node,
            direction_of_next_node,
            sensor_data.left,
        )

        # Number of turns to make (i.e. 1 or 2)
        # Straight has number of turns 1, since the turning state leaves
        # the junction, which is necessary for the straight state
        if (
            direction_to_turn == "straight"
            or (controller.direction - direction_of_next_node) % 2 == 1
        ):
            return [
                Turn(direction_to_turn),  # type: ignore
                Straight(self.adjacent_node),  # type: ignore
            ]
        else:
            return [
                Turn(direction_to_turn),  # type: ignore
                Turn(direction_to_turn),  # type: ignore
                Straight(self.adjacent_node),  # type: ignore
            ]
