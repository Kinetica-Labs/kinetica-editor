"""Balance along one axis. Two navigation inputs request travel and turn. Feedback comes from the IMU and wheel counts."""
from typing import NamedTuple
from math import atan2, pi, sin

Accel = Gyro = tuple
Count = int
AngularSpeed = float

# Hardware calibration: 1024 lines per wheel turn, both edges on A and B.
TICKS_PER_TURN = 4 * 1024
RAD_PER_TICK = 2 * pi / TICKS_PER_TURN
STILL_SECONDS = 1.25
MAX_SPEED = 5.0
# Wheel reference in rad/s and rad/s². A 0.30 m radius gives 0.48 m/s at full stick.
DRIVE_SPEED = 1.6
DRIVE_ACCEL = 3.4


class Wheels(NamedTuple):
    left_speed: AngularSpeed
    right_speed: AngularSpeed


def slew(current, target, limit):
    return current + max(-limit, min(limit, target - current))


class Balance:
    def __init__(self):
        self.reset()

    def reset(self):
        self.elapsed = self.sum_y = self.sum_z = self.sum_rate = 0.0
        self.tilt = self.tilt_rate = self.roll = self.roll_rate = 0.0
        self.bias = self.rest = 0.0
        self.zero = 0
        self.target = self.travel = self.steer = 0.0

    def step(self, accel, gyro, left, right, throttle, turn, dt):
        # Local X is parallel to the axle. Keep the chassis still at startup.
        ax, ay, az = accel
        if self.elapsed < STILL_SECONDS:
            self.elapsed += dt
            self.sum_y += ay * dt
            self.sum_z += az * dt
            self.sum_rate += gyro[0] * dt
            if self.elapsed >= STILL_SECONDS:
                self.bias = self.sum_rate / self.elapsed
                self.rest = atan2(self.sum_y, self.sum_z)
                self.zero = left + right
            return Wheels(0.0, 0.0)

        # Integrate gyro X, correcting drift with gravity when acceleration is plausible.
        tilt = self.tilt + (gyro[0] - self.bias) * dt
        if (0.8 * 9.81)**2 < ax*ax + ay*ay + az*az < (1.2 * 9.81)**2:
            error = sin(atan2(ay, az) - self.rest - tilt)
            self.bias -= 0.01 * error * dt
            tilt += 0.23 * error * dt

        # Subtract integer zero before converting to radians to preserve fine motion.
        roll = (left + right - self.zero) * 0.5 * RAD_PER_TICK
        alpha = dt / (0.0272 + dt)
        self.tilt_rate += alpha * (gyro[0] - self.bias - self.tilt_rate)
        self.roll_rate += alpha * ((roll - self.roll) / dt - self.roll_rate)
        self.tilt, self.roll = tilt, roll
        # Positive rotation rolls these joints toward -X. The right stick turns toward +Z.
        self.travel = slew(self.travel, -DRIVE_SPEED * throttle, DRIVE_ACCEL * dt)
        self.steer = slew(self.steer, -1.85 * turn, 5.5 * dt)
        self.target += self.travel * dt
        self.target = max(roll - 3.0, min(roll + 3.0, self.target))
        # Discrete LQR at 60 Hz for the 0.36 m axle offset. u = reference - K @ error.
        speed = (self.travel + 25.0713031 * tilt + 5.2816038 * self.tilt_rate
                 + 2.0134046 * (roll - self.target) + 2.8363594 * (self.roll_rate - self.travel))
        speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
        margin = MAX_SPEED - abs(speed)
        steer = max(-margin, min(margin, self.steer))
        return Wheels(speed + steer, speed - steer)


controller = Balance()


def compute(throttle: float, turn: float, accel: Accel, gyro: Gyro,
            left: Count, right: Count, *, dt: float) -> Wheels:
    if dt <= 0 or dt > 0.1:
        controller.reset()
        return Wheels(0.0, 0.0)
    return controller.step(accel, gyro, left, right, throttle, turn, dt)
