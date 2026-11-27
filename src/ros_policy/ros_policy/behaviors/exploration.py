import math
import random

from ..state import State
from .behavior import Behavior


# TODO move it to a proper place
MAX_TURN = math.ceil(2 * math.pi / (ANGULAR_SPEED := 1.5) / 0.1)    # 2π / 1.5 ≈ 4.19 s -> 4.19 / 0.1 ≈ 42 steps for a
                                                                    # full turn, where 0.1 is the step duration.


class Exploration(Behavior):
    """Random walk: straight runs and turns in place, both of random duration (in steps)."""

    def __init__(self, robot_state: State, movement_mu: float, movement_sigma: float, threshold: float = 0.1) -> None:
        self.state = robot_state
        self.threshold = threshold  # proximity in [0,1] above which a side obstacle triggers a turn
        # convert desired mu to lognormal mu; sigma is 0.5
        self.movement_parameters = (
            math.log(movement_mu ** 2 / math.sqrt(movement_mu ** 2 + movement_sigma ** 2)), # mu
            math.sqrt(math.log(1 + (movement_sigma ** 2 / movement_mu ** 2))) # sigma
        )
        self.duration = 0

    def reset(self) -> None:
        self.state.set_heading(magnitude=1, angle=0)
        self.duration = random.lognormvariate(*self.movement_parameters)

    def step(self) -> None:
        if max(self.state.front[:3]) > self.threshold:      # obstacle on the left: turn right in place
            self.state.set_heading(magnitude=1, angle=-math.pi)
            self.duration = random.randint(0, MAX_TURN)
        elif max(self.state.front[3:]) > self.threshold:    # obstacle on the right: turn left in place
            self.state.set_heading(magnitude=1, angle=math.pi)
            self.duration = random.randint(0, MAX_TURN)
        elif self.duration <= 0:                            # continue action until end
            if self.state.motors[0] == self.state.motors[1]:
                self.state.set_heading(magnitude=1, angle=random.choice((-math.pi, math.pi)))
                self.duration = random.randint(0, MAX_TURN)
            else:
                self.reset()
        self.duration = self.duration - 1
