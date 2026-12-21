"""Veto motion on stale odometry and block forward travel before the stereo blind zone."""
from math import isfinite
from typing import NamedTuple

blocked = False


class Stick(NamedTuple):
    throttle: float
    turn: float


def compute(throttle: float, turn: float, age_s: float, clearance_m: float, *, dt: float) -> Stick:
    global blocked
    if not 0 < dt <= .1:
        blocked = False
        return Stick(0., 0.)
    if (not 0 <= age_s <= .40 or clearance_m < 0 or kinetica_time_ns < 1_300_000_000
            or not all(map(isfinite, (throttle, turn, clearance_m)))):
        return Stick(0., 0.)
    blocked = clearance_m <= (.86 if blocked else .74)
    limit = 0. if blocked else min(.38, 1.1 * (clearance_m - .74))
    return Stick(max(0., min(limit, throttle)), max(-.68, min(.68, turn)))
