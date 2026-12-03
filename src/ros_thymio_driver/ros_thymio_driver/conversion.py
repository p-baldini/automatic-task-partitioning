"""Conversions between the raw Thymio variables and the units of the topics of the simulated robot (see ros_thymio)."""
import math

from typing import List, Sequence, Tuple

SENSOR_ANGLES = (0.69813, 0.34906, 0.0, -0.34906, -0.69813, math.pi, math.pi)  # rad, positive left (thymio_model)
COMM_INTENSITIES = 1400, 7000  # weakest and strongest reception the firmware accepts (ir_prox.c)


def normalize(values: Sequence[int], maximum: float) -> List[float]:
    """Readings scaled by `maximum` and clamped to [0, 1]."""
    return [min(max(value / maximum, 0.0), 1.0) for value in values]


def neighbors(payloads: Sequence[int], intensities: Sequence[int], comm_range: float) -> List[float]:
    """
    The robots heard, as flattened (range [m], bearing [rad, positive left]) pairs: one per payload (each robot sends
    its own) that reached at least one sensor (non-zero intensity). The bearing is the mean of the angles of the sensors
    that received the payload, weighted by intensity; the range shrinks linearly with the strongest intensity, from
    `comm_range` at the weakest reception to 0 at the strongest. Both are rough: calibrate comm_range on the robots.
    """
    heard = [(p, i, a) for p, i, a in zip(payloads, intensities, SENSOR_ANGLES) if i > 0]
    pairs = []
    for payload in {p for p, _, _ in heard}:
        receptions = [(i, a) for p, i, a in heard if p == payload]
        bearing = math.atan2(sum(i * math.sin(a) for i, a in receptions), sum(i * math.cos(a) for i, a in receptions))
        weakest, strongest = COMM_INTENSITIES
        closeness = (max(i for i, _ in receptions) - weakest) / (strongest - weakest)
        pairs += [comm_range * (1.0 - min(max(closeness, 0.0), 1.0)), bearing]
    return pairs


def wheel_targets(linear: float, angular: float, interwheel_distance: float, max_speed: float,
                  units_per_mps: float) -> Tuple[int, int]:
    """Motor targets (Thymio units) of the left and right wheels driving the given twist; each wheel is clamped to
    `max_speed` [m/s], as in ros_thymio."""
    clamp = lambda speed: min(max(speed, -max_speed), max_speed)
    delta = angular * interwheel_distance / 2
    return round(clamp(linear - delta) * units_per_mps), round(clamp(linear + delta) * units_per_mps)
