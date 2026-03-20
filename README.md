## Integrated Design Project
Our task was to design an autonomous robot that followed lines on a table, picked up reels from unknown locations, and deposited them to knnown locations based on the resistance of the reels.

## File and folder structure
### robot/
Contains the code to be flashed to the robot, including testing scripts and the main controller code

- `main.py` - run when the robot first starts. The main loop and logic to controll the start/restart button are included in this file.

- `robot.py` - contains the `Robot()` class, an interface which the controller uses to control hardware functions of the robot.

- `map.py` - contains the directed graph representing the table layout, and extra information relating to certain positions on the table.

- `config.py` - controller constants for tuning and configuration.

- `hw.py` - hardware wrapper classes for individual devices connected to the robot (motors, sensors, etc.)

- `utils.py` - various utility functions

### robot/controllers/
Contains the main controller class and states for the physical robot

- `front_controller.py` - the main controller class, `FrontController()`, which maintains a state machine internally and provides a `step()` method called at arbitrary frequency to poll sensors and update motor speeds/servo positions.

- `logic_states.py` - higher level controller states composed of other states which control the longer-term decision-making of the robot

- `movement_states.py` - lower level controller states that deal with the short time-horizon movement of the robot, i.e. line following, turning, reversing, etc.

- `path_finding.py` - controller states which deal with optimal pathfinding


### sim/
Contains code relating to the PyGame simulator. Largely similar to code in `robot/`, although `main.py` and `robot.py` significantly differ, as documented below.

- `main.py` - contains rendering code and main simulator loop.
- `robot.py` - contains the `Robot()` class, an interface which the controller uses to control hardware functions of the robot. The interface is the same as in `robot/robot.py` but the functions are emulating the behaviour of the actual sensors. Also contains physics and rendering code for the robot itself.
