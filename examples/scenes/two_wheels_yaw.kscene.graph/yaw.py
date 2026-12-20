"""In-place quarter turn and return using only the calibrated body IMU."""
from math import atan2, cos, pi, sin
from typing import NamedTuple

BodyQuaternion = tuple
Angle = float
MAX_TURN = 0.55


class Command(NamedTuple):
    throttle: float
    turn: float
    target: Angle
    measured: Angle


elapsed = 0.0
zero = 0.0


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def compute(attitude: BodyQuaternion, *, dt: float) -> Command:
    global elapsed, zero
    w, x, y, z = attitude
    # Project the rotated forward axis onto XZ. Positive turns go from +X to +Z.
    heading = atan2(2 * (x*z - w*y), 1 - 2 * (y*y + z*z))
    if dt <= 0 or dt > 0.1:
        elapsed = 0.0
        zero = heading
    else:
        elapsed += dt

    # Allow the downstream balance loop to tare its gyro and wheel counters.
    measured = wrap(heading - zero)
    target = pi / 2 if 2.0 <= elapsed < 6.0 else 0.0
    turn = max(-MAX_TURN, min(MAX_TURN, 1.5 * wrap(target - measured)))
    return Command(0.0, turn, target, measured)
