import itertools
import math
from enum import Enum, auto
from typing import Callable, Optional, Tuple

from ..state import State
from ..transitions.wide import is_wide
from .behavior import Behavior

PREY_DISTANCE = 0.096  # m, from the robot center to the center of a pushed prey (front tip 5.6 cm + prey radius 4 cm)
ORBIT_RADIUS = 0.14    # m, enough for the robot side (5.5 cm) to clear the prey (4 cm)

Target = Callable[[], Optional[Tuple[float, float]]]  # (distance [m], bearing [rad, positive left]), None if unknown


class Phase(Enum):
    PUSH = auto()     # slowly towards the object ahead until it touches the front, then push it to the target
    BACKOFF = auto()  # go round the object: back off to the orbit radius,
    TURN = auto()     # turn sideways, away from the object,
    ARC = auto()      # arc around the object,
    RETURN = auto()   # turn back until the object is seen ahead, with the target beyond it
    DONE = auto()     # finished: stand still


TIMED = (Phase.BACKOFF, Phase.TURN, Phase.ARC, Phase.RETURN)  # in order, each until its end step (see orbit)


class Transport(Behavior):
    """
    Pushes the object ahead to the target, whose location wrt the robot `target` gives (None while unknown).

    While the target is unknown, stands still and is done. Else, approaches the object slowly (`approach_speed`) until
    it touches the front (a reading above `contact`), then pushes it at `speed`, steering towards the target along arcs
    of radius at least `min_radius` (turning in place would lose the object). Whenever the object touches the front with
    the target more than `tolerance` off, goes round it (backs off, turns sideways, arcs around it, turns back until it
    sees it with the target within half `tolerance`), and approaches it again.

    Done, standing still, once within `radius` of the target, or when it cannot go on: what lies ahead looks wider than
    a prey for `wide_steps` steps in a row, or is a robot; or nothing is ahead for `lost_time`. Never drives forward
    while something wide (a wall, see `is_wide`) is ahead.
    """

    def __init__(self, robot_state: State, target: Target, speed: float = 0.05, approach_speed: float = 0.03,
                 arc_speed: float = 0.08, min_radius: float = 0.15, radius: float = 0.02,
                 tolerance: float = math.radians(60.0), threshold: float = 0.1, contact: float = 0.8,
                 centering_gain: float = 0.5, homing_gain: float = 1.0, wide_steps: int = 3,
                 lost_time: float = 1.0) -> None:
        self.state, self.target = robot_state, target
        self.speed, self.approach_speed, self.arc_speed = speed, approach_speed, arc_speed  # m/s
        self.max_homing, self.radius, self.tolerance = speed / min_radius, radius, tolerance  # rad/s, m, rad
        self.threshold, self.contact = threshold, contact  # proximity in [0,1]; contact 0.8: about 5 cm
        self.centering_gain = centering_gain               # rad/s per unit of left-right proximity
        self.homing_gain = homing_gain                     # rad/s per rad off the target
        self.wide_steps, self.lost_steps = wide_steps, round(lost_time / State.STEP_DURATION)
        self.wide = self.unseen = 0                        # steps in a row looking wide, and with nothing ahead
        self.phase, self.side, self.ends = Phase.PUSH, 1, ()  # side +1: go round keeping the object on the left

    @property
    def done(self) -> bool:
        return self.phase is Phase.DONE

    def reset(self) -> None:
        self.phase, self.wide, self.unseen = Phase.PUSH, 0, 0

    def step(self) -> None:
        target, front = self.target(), self.state.front
        if target is None:
            self.phase = Phase.DONE
        elif self.phase is Phase.PUSH:
            self.check(*target)
        elif self.phase is Phase.RETURN and max(front) > self.threshold and abs(target[1]) <= self.tolerance / 2:
            self.reset()
        if self.phase in TIMED:
            now = self.state.step_counter
            self.phase = next((phase for phase, end in zip(TIMED, self.ends) if now < end), Phase.DONE)
        self.move(target)

    def check(self, distance: float, bearing: float) -> None:
        """While pushing: finish, or start going round the object, as needed (see the class docstring)."""
        wide = is_wide(self.state.front, self.threshold)
        self.wide = self.wide + 1 if wide else 0
        self.unseen = self.unseen + 1 if max(self.state.front) <= self.threshold else 0
        stuck = self.wide >= self.wide_steps or self.state.robot_ahead or self.unseen >= self.lost_steps
        if distance <= self.radius or stuck:
            self.phase = Phase.DONE
        elif max(self.state.front) > self.contact and not wide and abs(bearing) > self.tolerance:
            self.orbit(bearing)

    def orbit(self, bearing: float) -> None:
        """Start going round the object, to the side and by the angle that put it between the robot and the target."""
        front = self.state.front
        left, right = front[0] + front[1], front[3] + front[4]
        # target about behind: either way works, so go round away from the object (side +1 first turns right)
        away = (left > right) - (right > left) if abs(bearing) > 2 * math.pi / 3 else 0
        self.side = away or (1 if bearing > 0 else -1)
        angle = abs(bearing) if self.side * bearing > 0 else 2 * math.pi - abs(bearing)
        durations = ((ORBIT_RADIUS - PREY_DISTANCE) / State.MAX_WHEEL_SPEED, math.pi / 2 / State.ANGULAR_SPEED,
                     angle * ORBIT_RADIUS / self.arc_speed, 2 * math.pi / (State.ANGULAR_SPEED / 2))  # return: a turn
        now = self.state.step_counter
        self.ends = [now + s for s in itertools.accumulate(round(d / State.STEP_DURATION) for d in durations)]
        self.phase = Phase.BACKOFF

    def move(self, target: Optional[Tuple[float, float]]) -> None:
        linear, angular = self.velocity(target)
        # never push against walls: odometry would count it as motion
        self.state.set_velocity(min(0.0, linear) if is_wide(self.state.front, self.threshold) else linear, angular)

    def velocity(self, target: Optional[Tuple[float, float]]) -> Tuple[float, float]:
        """Linear [m/s] and angular [rad/s] speed of the current phase."""
        front = self.state.front
        if self.phase is Phase.PUSH:
            touching = max(front) > self.contact  # before, steering would miss the object and speed would kick it away
            homing = self.homing_gain * target[1] if touching else 0.0
            homing = max(-self.max_homing, min(self.max_homing, homing))
            centering = self.centering_gain * (front[0] + front[1] - front[3] - front[4])
            return self.speed if touching else self.approach_speed, homing + centering
        if self.phase is Phase.DONE:
            return 0.0, 0.0
        if self.phase is Phase.BACKOFF:
            return -State.MAX_WHEEL_SPEED, 0.0
        if self.phase is Phase.TURN:
            return 0.0, -self.side * State.ANGULAR_SPEED
        if self.phase is Phase.ARC:
            return self.arc_speed, self.side * self.arc_speed / ORBIT_RADIUS
        return 0.0, self.side * State.ANGULAR_SPEED / 2  # RETURN: turn slowly back towards the object
