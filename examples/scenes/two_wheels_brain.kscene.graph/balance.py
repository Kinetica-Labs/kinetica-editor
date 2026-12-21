"""Balance first, using remaining wheel speed for differential steering."""
from typing import NamedTuple

Angle = AngularSpeed = float
DRIVE_SPEED = 3.2  # rad/s at full stick, 0.96 m/s at the wheel rim
DRIVE_ACCEL = 3.4
MAX_SPEED = 6.0  # includes balance and steering authority
STICK_MPS = globals().get("STICK_MPS", .55)
STICK_RADPS = globals().get("STICK_RADPS", 2.04)


class Wheels(NamedTuple):
    left_speed: AngularSpeed
    right_speed: AngularSpeed


def slew(current, target, limit):
    return current + max(-limit, min(limit, target - current))


target = travel = steer = 0.0


def compute(throttle: float, turn: float, pitch: Angle, pitch_rate: AngularSpeed,
            wheel: Angle, wheel_rate: AngularSpeed, *, dt: float) -> Wheels:
    global target, travel, steer
    if dt <= 0 or dt > 0.1 or abs(pitch) > 0.85:
        target = wheel
        travel = steer = 0.0
        return Wheels(0.0, 0.0)
    # Differential drive: 0.30 m wheel radius and 0.50 m track.
    linear_mps = STICK_MPS * max(-1., min(1., throttle))
    yaw_rate = STICK_RADPS * max(-1., min(1., turn))
    throttle = linear_mps / (DRIVE_SPEED * .30)
    turn = yaw_rate * .50 / (2 * 1.85 * .30)
    travel = slew(travel, -DRIVE_SPEED * throttle, DRIVE_ACCEL * dt)
    steer = slew(steer, -1.85 * turn, 5.5 * dt)
    target = max(wheel - 3.0, min(wheel + 3.0, target + travel * dt))
    # Discrete LQR at 60 Hz for the 0.36 m axle offset.
    speed = (travel + 25.0713031 * pitch + 5.2816038 * pitch_rate
             + 2.0134046 * (wheel - target) + 2.8363594 * (wheel_rate - travel))
    speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
    margin = MAX_SPEED - abs(speed)
    differential = max(-margin, min(margin, steer))
    return Wheels(speed + differential, speed - differential)
