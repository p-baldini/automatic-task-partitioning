"""Online, robot-local evaluation of the running FSM, accumulated step by step."""
from operator import sub

from .state import State, Zone
from .transitions.wide import is_wide

PUSH_REWARD = 1_000.0      # per meter a carried prey gets closer to the nest
DEPOSIT_REWARD = 10_000.0  # per prey moved into the nest (and penalty per prey moved out of it)
CARRY_THRESHOLD = 0.8      # front proximity of a touched prey: closer than about 5 cm
CARRY_STEPS = 10           # steps in a row pushing a prey before it counts as carried


class Evaluation:
    """
    Score of the robot behavior since the last reset; higher is better. Each step:
    - carrying a prey earns `PUSH_REWARD` per meter it got closer to the nest (by odometry; nothing while the nest is
      unknown), and costs as much per meter it got farther;
    - carrying a prey into the nest earns `DEPOSIT_REWARD`, and out of it costs as much.

    Carrying a prey means pushing it: moving forward with something narrow touching the front (a front reading above
    `CARRY_THRESHOLD`) for at least `CARRY_STEPS` steps in a row. Things just seen ahead (e.g., another robot) do not
    count, nor does backing away from a prey (e.g., out of the nest, after a deposit), nor pushing a robot heard ahead.
    """

    def __init__(self, robot: State, threshold: float) -> None:
        self.robot = robot
        self.threshold = threshold
        self.in_nest = None   # None before the first step
        self.pushed = 0       # steps in a row pushing something narrow
        self.moved = False    # whether the last command moved the robot forward (the current readings result from it)
        self.distance = None  # m from the nest at the last step; None while the nest is unknown
        self.score = 0.0

    def reset(self) -> None:
        self.score = 0.0

    def step(self) -> None:
        """Update the score with the current robot state (call once per step, after the FSM set the motors)."""

        # Check if a prey (a small, passive, entity) is ahead of the robot (within a distance threshold)
        prey_ahead = max(self.robot.front) > CARRY_THRESHOLD and \
            not is_wide(self.robot.front, self.threshold) and \
            not self.robot.robot_ahead

        # Count the number of steps during which the robot pushed a prey while moving
        self.pushed = self.pushed + 1 if self.moved and prey_ahead else 0
        self.moved = self.robot.direction()[0] > 0

        # If the robot is carrying a prey and knows the location of the nest, prize it for movements towards it
        distance = None if self.robot.nest_location is None else self.robot.nest_location[0]
        if self.pushed >= CARRY_STEPS and self.robot.zone is not Zone.NEST and distance is not None and self.distance is not None:
            self.score += PUSH_REWARD * (self.distance - distance)
        self.distance = distance

        # Check prize for prey deposit
        in_nest = self.robot.zone is Zone.NEST
        if self.pushed >= CARRY_STEPS and self.in_nest is not None and in_nest != self.in_nest:
            self.score += DEPOSIT_REWARD if in_nest else -DEPOSIT_REWARD
        self.in_nest = in_nest
