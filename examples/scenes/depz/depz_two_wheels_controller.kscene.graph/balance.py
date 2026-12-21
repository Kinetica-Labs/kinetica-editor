"""Two-wheel balance using only the chassis IMU and the two encoders."""
from math import atan2

Quaternion = tuple
Angle = AngularSpeed = float

# The worker owns this state for one node and one run.
zero = previous = None
tilt_rate = roll_rate = 0.0


def compute(imu: Quaternion, left: Angle, right: Angle, *, dt: float) -> AngularSpeed:
    global zero, previous, tilt_rate, roll_rate

    # Rotate world up into the chassis frame. Local X is the wheel axle.
    w, x, y, z = imu
    up_y = 2 * (y * z + w * x)
    up_z = 1 - 2 * (x * x + y * y)
    tilt = atan2(up_y, up_z)
    roll = (left + right) / 2

    if previous is None or dt <= 0:
        zero = previous = (tilt, roll)
        tilt_rate = roll_rate = 0.0
        return 0.0

    # Smooth the finite differences to reduce encoder quantization noise.
    tilt_rate += 0.38 * ((tilt - previous[0]) / dt - tilt_rate)
    roll_rate += 0.38 * ((roll - previous[1]) / dt - roll_rate)
    previous = (tilt, roll)
    speed = (10.0 * (tilt - zero[0]) + 3.5 * tilt_rate
             + 1.4 * (roll - zero[1]) + 2.538 * roll_rate)
    return max(-5.0, min(5.0, speed))
