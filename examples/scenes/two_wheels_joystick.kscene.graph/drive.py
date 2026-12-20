"""Drive by stick, holding the requested heading with the roof IMU."""
from math import atan2, cos, sin
from typing import NamedTuple

BodyQuaternion = tuple
Angle = float
YAW_RATE = 0.85  # rad/s at full stick
MAX_TURN = 1.0
LATERAL_ACCEL = 0.80  # m/s², nominal limit on the commanded arc


class Command(NamedTuple):
    throttle: float
    turn: float
    target: Angle
    measured: Angle


elapsed = zero = target = 0.0


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def compute(forward: float, steering: float, connected: float,
            attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Command:
    global elapsed, zero, target
    w, x, y, z = attitude
    heading = atan2(2 * (x*z - w*y), 1 - 2 * (y*y + z*z))
    if dt <= 0 or dt > 0.1:
        zero = heading
        elapsed = 0.0
    else:
        elapsed += dt
    measured = wrap(heading - zero)
    # Keep balancing through calibration and a controller disconnect.
    if elapsed < 1.3 or not connected:
        target = measured
        return Command(0.0, 0.0, target, measured)

    # Limit heading lead if the wheels saturate. Positive yaw turns +X toward +Z.
    limit = min(YAW_RATE, LATERAL_ACCEL / max(abs(speed_mps), 0.01))
    rate = limit * steering
    error = wrap(target + rate * dt - measured)
    error = max(-0.25, min(0.25, error))
    target = wrap(measured + error)
    # Ideal differential yaw rate per unit turn: 2 * 1.85 rad/s * 0.30 m / 0.50 m.
    turn = max(-MAX_TURN, min(MAX_TURN, rate / 2.22 + 2.5 * error))
    return Command(forward, turn, target, measured)
