import math
from enum import Enum, auto

from ..state import State
from ..transitions.wide import is_wide
from .behavior import Behavior

PREY_DISTANCE = 0.096  # m, from the robot center to the center of a pushed prey (front tip 5.6 cm + prey radius 4 cm)
ORBIT_RADIUS = 0.14    # m, enough for the robot side (5.5 cm) to clear the prey (4 cm)


class Phase(Enum):
    APPROACH = auto()  # slowly towards the prey ahead, until it touches the front
    BACKOFF = auto()   # orbit: back off to the orbit radius,
    TURN = auto()      # turn sideways, away from the prey,
    ARC = auto()       # arc around the prey,
    RETURN = auto()    # turn back until the prey is seen ahead, with the nest beyond it
    DONE = auto()      # finished: the prey touches the front, with the nest beyond it
    WALL = auto()      # finished: what lies ahead is wider than a prey, or a robot
    LOST = auto()      # finished: the prey is nowhere to be seen


class Align(Behavior):
    """
    Gets the robot behind the prey ahead, as seen from the nest, so that pushing it straight takes it to the nest.

    Approaches the prey slowly until it touches the front. Then, if the nest (by odometry) lies more than `tolerance`
    off, goes round the prey by the nest bearing (backs off, turns sideways, arcs around it, turns back until it sees it
    again with the nest within half `tolerance`, so that the push needs only small corrections) and approaches it again.
    """

    def __init__(self, robot_state: State, tolerance: float = math.radians(60.0), threshold: float = 0.1,
                 contact: float = 0.8, approach_speed: float = 0.03, arc_speed: float = 0.08,
                 centering_gain: float = 0.5, wide_steps: int = 3, lost_time: float = 2.0) -> None:
        self.state, self.tolerance = robot_state, tolerance             # rad
        self.threshold, self.contact = threshold, contact               # proximity in [0,1]; 0.8: about 5 cm
        self.approach_speed, self.arc_speed = approach_speed, arc_speed  # m/s
        self.centering_gain = centering_gain                            # rad/s per unit of left-right proximity
        self.wide_steps, self.wide = wide_steps, 0                      # steps in a row looking wide, while approaching
        self.lost_steps, self.unseen = round(lost_time / State.STEP_DURATION), 0  # steps in a row with nothing ahead
        self.phase, self.side, self.ends = Phase.APPROACH, 1, {}        # side +1: orbit keeping the prey on the left

    @property
    def done(self) -> bool:
        return self.phase in (Phase.DONE, Phase.WALL, Phase.LOST)

    def reset(self) -> None:
        self.phase, self.wide, self.unseen = Phase.APPROACH, 0, 0

    def step(self) -> None:
        now, front = self.state.step_counter, self.state.front
        if self.phase in (Phase.APPROACH, Phase.DONE):
            self.phase = Phase.APPROACH  # done only while the prey touches the front
            self.wide = self.wide + 1 if is_wide(front, self.threshold) else 0
            self.unseen = self.unseen + 1 if max(front) <= self.threshold else 0
            if self.wide >= self.wide_steps or self.state.robot_ahead:
                self.phase = Phase.WALL
            elif self.unseen >= self.lost_steps:
                self.phase = Phase.LOST
            elif max(front) > self.contact and not is_wide(front, self.threshold):
                bearing = self.state.nest_bearing
                if bearing is None or abs(bearing) <= self.tolerance:
                    self.phase = Phase.DONE
                else:
                    self._orbit(bearing)
        elif self.phase is Phase.RETURN and max(front) > self.threshold:
            bearing = self.state.nest_bearing
            if bearing is None or abs(bearing) <= self.tolerance / 2:
                self.phase, self.wide, self.unseen = Phase.APPROACH, 0, 0
        while self.phase in self.ends and now >= self.ends[self.phase]:  # timed phases of the orbit
            self.phase = {Phase.BACKOFF: Phase.TURN, Phase.TURN: Phase.ARC, Phase.ARC: Phase.RETURN,
                          Phase.RETURN: Phase.LOST}[self.phase]
        self._move()

    def _orbit(self, bearing: float) -> None:
        """Start going round the prey, to the side and by the angle that put it between the robot and the nest."""
        if abs(bearing) > 2 * math.pi / 3:  # nest about behind: either way, go round away from the prey
            front = self.state.front
            # the first turn is to the right with side +1: then the prey must be on the left
            away = (front[0] + front[1] > front[3] + front[4]) - (front[3] + front[4] > front[0] + front[1])
            self.side = away or (1 if bearing > 0 else -1)
            angle = abs(bearing) if self.side * bearing > 0 else 2 * math.pi - abs(bearing)
        else:
            self.side, angle = (1 if bearing > 0 else -1), abs(bearing)
        steps = lambda seconds: round(seconds / State.STEP_DURATION)
        backoff_end = self.state.step_counter + steps((ORBIT_RADIUS - PREY_DISTANCE) / State.MAX_WHEEL_SPEED)
        turn_end = backoff_end + steps(math.pi / 2 / State.ANGULAR_SPEED)
        arc_end = turn_end + steps(angle * ORBIT_RADIUS / self.arc_speed)
        return_end = arc_end + steps(2 * math.pi / (State.ANGULAR_SPEED / 2))  # a whole turn back, at most
        self.phase, self.ends = Phase.BACKOFF, {Phase.BACKOFF: backoff_end, Phase.TURN: turn_end, Phase.ARC: arc_end,
                                                Phase.RETURN: return_end}

    def _move(self) -> None:
        front = self.state.front
        if self.phase in (Phase.APPROACH, Phase.DONE):
            centering = self.centering_gain * (front[0] + front[1] - front[3] - front[4])
            self.state.set_velocity(self.approach_speed, centering)
        elif self.phase in (Phase.WALL, Phase.LOST):
            self.state.set_velocity(0.0, 0.0)
        elif self.phase is Phase.BACKOFF:
            self.state.set_velocity(-State.MAX_WHEEL_SPEED, 0.0)
        elif self.phase is Phase.TURN:
            self.state.set_velocity(0.0, -self.side * State.ANGULAR_SPEED)
        elif self.phase is Phase.ARC:
            self.state.set_velocity(self.arc_speed, self.side * self.arc_speed / ORBIT_RADIUS)
        else:  # RETURN: turn slowly back towards the prey
            self.state.set_velocity(0.0, self.side * State.ANGULAR_SPEED / 2)
