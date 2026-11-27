import math
import random
from collections import deque

from ..state import State
from ..transitions.wide import is_wide
from .behavior import Behavior

FLOOR_STEP = 1 / 255  # smallest change of the floor level (the ground sensors read 8-bit gray levels)


class Thigmotaxis(Behavior):
    """
    Klinotaxis on the floor gradient, too shallow to be sensed across the two ground sensors (run and tumble): goes
    straight while the floor got lighter (climb) or darker (descend) by more than `threshold` over the last `window`
    steps, else turns in place by a random angle and tries again. On a uniform floor, goes straight. Something wide
    ahead (e.g., a wall) makes it turn too, so that it never pushes against walls.
    """

    def __init__(self, robot_state: State, window: int = 15, threshold: float = 0.006, climb: bool = True,
                 obstacle_threshold: float = 0.1) -> None:
        self.state = robot_state
        self.threshold, self.sign = threshold, 1.0 if climb else -1.0
        self.obstacle_threshold = obstacle_threshold  # proximity in [0,1]
        self.history, self.turn, self.turn_end = deque(maxlen=window + 1), 0, 0

    def reset(self) -> None:
        self.history.clear()
        self.turn = self.turn_end = 0

    def step(self) -> None:
        if self.turn and self.state.step_counter >= self.turn_end:  # tumble over: run, and judge it on a whole new window
            self.turn = 0
            self.history.clear()
        if not self.turn and is_wide(self.state.front, self.obstacle_threshold):
            self.tumble()
        elif not self.turn:
            self.history.append(self.state.level)
            if len(self.history) == self.history.maxlen:
                progress = self.sign * (self.history[-1] - self.history[0])
                uniform = max(self.history) - min(self.history) < FLOOR_STEP / 2
                if progress <= self.threshold and not uniform:
                    self.tumble()
        self.state.set_heading(magnitude=1, angle=self.turn * math.pi)

    def tumble(self) -> None:
        """Start turning in place by a random angle, to a random side."""
        self.turn = random.choice((-1, 1))
        angle = random.uniform(math.pi / 4, math.pi)
        self.turn_end = self.state.step_counter + max(1, round(angle / State.ANGULAR_SPEED / State.STEP_DURATION))
