from __future__ import annotations

import math

from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple


class Zone(Enum):
    """Floor areas, as seen by the ground sensors. Values are [low, high) floor levels."""
    NEST = -math.inf, 0.005  # black disc on the left side (gray levels 0-1 out of 255)
    GRADIENT = 0.005, 0.5    # left side: darker and darker towards the nest (never exceeds 127/255 = 0.498)
    SOURCE = 0.5, 0.75       # uniform gray right side, where the preys are (128/255 = 0.502)
    BAND = 0.75, math.inf    # white vertical band in the middle of the arena

    def __contains__(self, level: float) -> bool:
        return self.value[0] <= level < self.value[1]


@dataclass
class State:
    """Latest known robot state and information."""
    INTERWHEEL_DISTANCE = 0.08          # m, as in ros_thymio
    MAX_WHEEL_SPEED = 0.1               # m/s, ros_thymio's default max_wheel_speed (10 cm/s)
    ANGULAR_SPEED = 1.5                 # rad/s
    STEP_DURATION = 0.1                 # 100ms

    step_counter: int = 0               # a value containing the steps count since the start of the simulation.
    proximity: Tuple[7 * float] = None  # 7 values in [0,1]: the first 5 contain the value of the front proximity
                                        # sensors, left to right; the last 2 contains the value of the 2 rear sensors.
    ground: Tuple[2 * float] = None     # 2 values in [0,1]: left and right readings; empty until the first reading.
    motors: Tuple[2 * float] = None     # 2 values in [0,1]: left and right speeds.
    heading: Optional[Tuple[float, float]] = None  # (distance [m], angle [rad]) of the robot from the nest, the angle
                                        # wrt the robot facing (positive left), at odometry_step; None if
                                        # the nest is unknown. Kept up to date by odometry (see set_speed).
    odometry_step: int = 0              # step at which the heading was last updated.
    neighbors: List[Tuple[float, Tuple[float, float]]] = None   # (range [m], bearing [rad, positive left]) of the robots heard (range and
                                        # bearing through the IR: only those facing the robot with their front or rear)

    def set_nest(self) -> None:
        """The robot is at the nest now: from here on, odometry tracks the heading (see nest)."""
        self.heading, self.odometry_step = (0.0, 0.0), self.step_counter

    @property
    def robot_ahead(self) -> bool:
        """Whether another robot is heard right ahead: what the front sensors see there is not (just) a prey."""
        return any(r <= 0.2 and abs(b) <= math.radians(60) for r, b in self.neighbors or ())

    @property
    def nest(self) -> Optional[Tuple[float, float]]:
        """The heading now: (distance [m], angle [rad]) of the robot from the nest; none if the nest is unknown."""
        return odometry(self)

    @property
    def nest_location(self) -> Optional[Tuple[float, float]]:
        """(distance [m], bearing [rad] wrt the robot facing, positive left) of the nest; None if unknown."""
        if self.nest is None:
            return None
        # The nest lies opposite to the robot as seen from the nest
        return self.nest[0], math.atan2(math.sin(self.nest[1] + math.pi), math.cos(self.nest[1] + math.pi))

    @property
    def nest_bearing(self) -> Optional[float]:
        """Direction [rad] of the nest wrt the robot facing (positive left); None if unknown, or if at the nest."""
        return None if self.nest_location is None or self.nest_location[0] < 1e-3 else self.nest_location[1]

    @property
    def front(self) -> Tuple[float]:
        """Utility to access the front proximity readings."""
        return self.proximity[:5]

    @property
    def rear(self) -> Tuple[float]:
        """Utility to access the rear proximity readings."""
        return self.proximity[-2:]

    @property
    def level(self) -> float:
        """Mean floor level under the ground sensors."""
        return sum(self.ground) / len(self.ground) if self.ground else 0.0

    @property
    def zone(self) -> Optional[Zone]:
        """Zone under the ground sensors, or None before the first reading."""
        if not self.ground:
            return None
        if any(g in Zone.BAND for g in self.ground):  # straddling the band edges counts as band
            return Zone.BAND
        # Both sensors in the same zone; mixed readings (e.g., on the nest edge) count as gradient
        return next((z for z in Zone if all(g in z for g in self.ground)), Zone.GRADIENT)

    def set_heading(self, magnitude: float, angle: float) -> None:
        """Convert magnitude and direction to left and right wheel speeds and set them to the robot."""
        angle = math.atan2(math.sin(angle), math.cos(angle))  # normalize to [-pi, pi]
        linear = magnitude * max(0.0, math.cos(angle)) * self.MAX_WHEEL_SPEED
        angular = max(-self.ANGULAR_SPEED, min(self.ANGULAR_SPEED, angle)) * self.INTERWHEEL_DISTANCE / 2
        self.set_speed((linear - angular) / self.MAX_WHEEL_SPEED , (linear + angular) / self.MAX_WHEEL_SPEED)

    def set_speed(self, left_velocity: float, right_velocity: float) -> None:
        """
        Set left and right wheel speeds of the motors (in [-1,1]; if one exceeds, both are scaled down, keeping the
        curvature). Update the nest position accordingly.
        """
        self.heading, self.odometry_step = odometry(self), self.step_counter
        scale = max(1.0, abs(left_velocity), abs(right_velocity))
        self.motors = [round(left_velocity / scale, 2), round(right_velocity / scale, 2)]
        # TODO: check very carefully that this method is called only once per computation step, otherwise it may cause errors in the odometry. Also, consider if there is a better way to manage it.

    def direction(self) -> Tuple[float, float]:
        """Linear [m/s] and angular [rad/s] speed of the robot movement."""
        left, right = (m * self.MAX_WHEEL_SPEED for m in self.motors)
        return (left + right) / 2, (right - left) / self.INTERWHEEL_DISTANCE


def odometry(state: State) -> Optional[Tuple[float, float]]:
    """The heading now, given the motors kept their speeds since odometry_step."""
    dt = (state.step_counter - state.odometry_step) * state.STEP_DURATION
    if state.heading is None or dt <= 0 or not state.motors:
        return state.heading
    left, right = (m * state.MAX_WHEEL_SPEED for m in state.motors)
    linear, angular = (left + right) / 2, (right - left) / state.INTERWHEEL_DISTANCE
    turn = angular * dt
    # Constant speeds drive an arc: its chord points halfway through the turn
    chord = linear * dt if abs(turn) < 1e-9 else 2 * linear / angular * math.sin(turn / 2)
    # Add the step to the heading, then turn the heading by the robot turn (the angle is wrt the robot facing)
    distance, angle = state.heading
    x = distance * math.cos(angle) + chord * math.cos(turn / 2)
    y = distance * math.sin(angle) + chord * math.sin(turn / 2)
    angle = math.atan2(y, x) - turn
    return math.hypot(x, y), math.atan2(math.sin(angle), math.cos(angle))
