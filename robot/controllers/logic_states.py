from config import STRAIGHT_SPEED, GIVE_UP_TIME, DEAD_REVERSE_TIME
import utils
import time
from controllers.front_controller import State, FrontController, adjacent_rib
from controllers.path_finding import MoveToAdjacentNode, ShortestPath
from controllers.movement_states import Flip, DeadReverse, Park
from map import DEPOT_NODES, SPINES, UPSTAIRS


class StartingBay(State):
    """
    Code to exit the starting bay
    """

    def run(self, controller: "FrontController") -> State:
        sensor_data = controller.sensor_data()
        # Start search path if out of box
        if sensor_data.on_line():
            return SearchPath()
        # Move straight otherwise
        controller.set_l_speed(STRAIGHT_SPEED)
        controller.set_r_speed(STRAIGHT_SPEED)
        return StartingBay()


class SearchPath(State):
    """
    Initial searching path
    """

    def run(self, controller: "FrontController"):
        # Each set of ribs to visit
        first_spines = SPINES[:6]
        second_spines = SPINES[6:12]
        third_spines = SPINES[12:18]
        fourth_spines = SPINES[18:]
        if controller.bottom:
            return (
                # Go to first set of spines (bottom right on sim)
                [ShortestPath(9)]
                # Go to each spine and check if there is a reel
                + utils.flatten_2(
                    [[MoveToAdjacentNode(node), DetectReel()] for node in first_spines]
                )
                # Go to second set of spines (top right on sim)
                # + [ShortestPath(12)]
                # Go to each spine and check if there is a reel
                # + utils.flatten_2(
                #     [[MoveToAdjacentNode(node), DetectReel()] for node in second_spines]
                # )
                # Go to dead end and flip
                # + [MoveToAdjacentNode(62), Flip()]
                # # Go to third set of spines (top left on sim)
                # + [ShortestPath(10)]
                # Go to each spine and check if there is a reel
                # + utils.flatten_2(
                #     [[MoveToAdjacentNode(node), DetectReel()] for node in third_spines]
                # )
                # Go to dead end and flip
                # + [MoveToAdjacentNode(61), Flip()]
                # Go to fourth set of spines (bottom right on sim)
                + [ShortestPath(63)]
                # Go to each spine and check if there is a reel
                + utils.flatten_2(
                    [[MoveToAdjacentNode(node), DetectReel()] for node in fourth_spines]
                )
                # Drop reel if holding and then start collecting reels
                + [GoToDepot(), CollectReels()]
            )
        return (                
            # Go to second set of spines (top right on sim)
            [ShortestPath(12)]
            # Go to each spine and check if there is a reel
            + utils.flatten_2(
                [[MoveToAdjacentNode(node), DetectReel()] for node in second_spines]
            )
            # Go to dead end and flip
            + [MoveToAdjacentNode(62), Flip()]
            # Go to third set of spines (top left on sim)
            + [ShortestPath(10)]
            # Go to each spine and check if there is a reel
            + utils.flatten_2(
                [[MoveToAdjacentNode(node), DetectReel()] for node in third_spines]
            )
            # Go to dead end and flip
            + [MoveToAdjacentNode(61), Flip()]
            # Drop reel if holding and then start collecting reels
            + [GoToDepot(), CollectReels()]

        )

class GoToDepot(State):
    """
    Go to the correct depot if holding a reel and deposit it
    """

    def run(self, controller: "FrontController"):
        # Skip state if not holding a reel
        if controller.robot.box_holding is None:
            return []
        # If holding a reel, go to the corresponding depot, deposit it and flip out
        controller.pickups += 1
        return [
            ShortestPath(DEPOT_NODES[controller.robot.box_holding]),
            Deposit(),
            DeadReverse(DEAD_REVERSE_TIME),
            Flip(),
        ]


class Deposit(State):
    """
    Drop the reel
    """

    def run(self, controller: "FrontController"):
        controller.stop()
        controller.robot.drop()
        return []


class TurnAndPickup(State):
    """
    Assumes currently at a spine. Moves into the rib,
    picks up the reel and returns to the spine.
    """

    def run(self, controller: "FrontController"):
        return [
            MoveToAdjacentNode(adjacent_rib(controller.position)),
            # DeadReverse(500),
            # Straight(adjacent_rib(controller.position)),
            Pickup(),
            DeadReverse(DEAD_REVERSE_TIME),
            Flip(),
            DeadReverse(500),
            MoveToAdjacentNode(controller.position),
        ]


class CollectReels(State):
    """
    2nd major state (with SearchPath), collects found reels until no more known
    """

    def run(self, controller: "FrontController"):
        # If got all the reels or too much time has passed to collect another reel, finish
        now = time.ticks_ms()
        
        if len(filter(lambda x: x not in UPSTAIRS, controller.reel_spines)) == 0:
            controller.bottom = False 

        if (
            controller.pickups == 8
            or time.ticks_diff(now, controller.start_time) > GIVE_UP_TIME
        ):
            return Finish()
        elif len(controller.reel_spines) == 0:
            return SearchPath()

        # Sort reels by distance from robot
        controller.reel_spines.sort(
            key=lambda spine: len(controller.shortest_path_to(spine))
        )

        # Next reel to pick
        reel_spine = controller.reel_spines.pop(0)
        # Go to the spine, pick up the reel, go to the
        # corresponding depot and collect more reels.
        return [
            ShortestPath(reel_spine),
            TurnAndPickup(),
            GoToDepot(),
            CollectReels(),
        ]


class DetectReel(State):
    """
    Stop robot and detect reel. Pick it up if not carrying one,
    otherwise store its spine's position
    """

    def run(self, controller: "FrontController"):
        controller.stop()
        detected_box = controller.detected_box()

        if detected_box and (controller.robot.box_holding is None):
            return TurnAndPickup()
        elif detected_box:
            controller.reel_spines.append(controller.position)
            utils.log("reel nodes", controller.reel_spines)
        return []


class Pickup(State):
    """
    Pick up a reel
    """

    def run(self, controller: "FrontController"):
        controller.stop()
        controller.robot.grab(controller.position in UPSTAIRS)
        return []


class Finish(State):
    """
    Go back to start and park.
    """

    def run(self, controller: "FrontController"):
        return [ShortestPath(7), Park()]
