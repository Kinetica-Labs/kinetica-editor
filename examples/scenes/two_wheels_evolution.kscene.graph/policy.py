"""Bounded 3-4-2 neural gains between the planner and the balance controller."""
from math import isfinite, tanh
from typing import NamedTuple

WEIGHTS = [0.0, 0.0, -0.175602, 0.218262, -0.657723, 0.0, -0.591271, -0.241089, 0.602218, 0.812888, 0.0, 0.205133, 0.685704, -0.682545, 0.0, 0.0, 0.0, 0.0, -0.578034, 0.885819, 0.0, -0.404244, 0.074692, -0.306474, 0.063045, -0.082296]


class Command(NamedTuple):
    drive: float
    steer: float


def layer(features, start, width):
    stride = len(features) + 1
    values = []
    for offset in range(start, start + width * stride, stride):
        value = WEIGHTS[offset]
        for index, feature in enumerate(features, 1):
            value += WEIGHTS[offset + index] * feature
        values.append(tanh(value))
    return values


def compute(throttle: float, turn: float, speed_mps: float, *, dt: float) -> Command:
    if not (0 < dt <= .1) or not all(map(isfinite, (throttle, turn, speed_mps))):
        return Command(0., 0.)
    # Reflection symmetry and positive gains preserve turn direction and a commanded stop.
    hidden = layer((abs(throttle) / .65, abs(turn) / .85, min(abs(speed_mps), 1.)), 0, 4)
    drive, steer = layer(hidden, 16, 2)
    return Command(max(-.8, min(.8, throttle * (1 + .22 * drive))),
                   max(-1., min(1., turn * (1 + .15 * steer))))
