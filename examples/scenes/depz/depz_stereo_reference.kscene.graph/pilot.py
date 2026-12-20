"""Steer toward the local reference. Neutral commands leave the balance loop alive."""
from math import cos, isfinite
from typing import NamedTuple

Angle = float
# Distances are from the axle. Near depth cuts off at 0.35 m in front of
# the camera, mounted 0.217 m forward. Reserve room for latency and braking.
STOP_M = .74
RESUME_M = .86
blocked = False


class Stick(NamedTuple):
    throttle: float
    turn: float


def compute(bearing: Angle, range_m: float, age_s: float, clearance_m: float, *, dt: float) -> Stick:
    global blocked
    if (not 0 < dt <= .1 or kinetica_time_ns < 1_300_000_000 or not 0 <= age_s <= .40
            or not all(map(isfinite, (bearing, range_m, clearance_m))) or range_m <= .02
            or clearance_m < 0):
        return Stick(0., 0.)
    blocked = clearance_m <= (RESUME_M if blocked else STOP_M)
    turn = max(-.68, min(.68, 2.4 * bearing))
    speed = 0. if blocked else min(.38, .82 * range_m, 1.1 * (clearance_m - STOP_M))
    return Stick(speed * max(0., cos(bearing)) ** 4 * (1. - .65 * abs(turn)), turn)
