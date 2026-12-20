"""Independent heading trace from the left-to-right GNSS baseline."""
from math import atan2, cos, sin

Position = tuple
Angle = float
zero = 0.0


def compute(left: Position, right: Position, *, dt: float) -> Angle:
    global zero
    dx, dz = right[0] - left[0], right[2] - left[2]
    if dx*dx + dz*dz < 1e-8:
        raise ValueError("Cannot measure heading with a vertical or zero baseline")
    yaw = atan2(-dx, dz)
    if dt <= 0:
        zero = yaw
    return atan2(sin(yaw - zero), cos(yaw - zero))
