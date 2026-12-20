"""Balance along one axis. Only IMU samples, signed peripheral counts and elapsed seconds enter the loop."""
from math import atan2, pi, sin

Accel = Gyro = tuple
Count = int
AngularSpeed = float

# Hardware calibration: 1024 lines per wheel turn, both edges on A and B.
TICKS_PER_TURN = 4 * 1024
RAD_PER_TICK = 2 * pi / TICKS_PER_TURN
STILL_SECONDS = 1.25
MAX_SPEED = 5.0


class Balance:
    def __init__(self):
        self.reset()

    def reset(self):
        self.elapsed = self.sum_y = self.sum_z = self.sum_rate = 0.0
        self.tilt = self.tilt_rate = self.roll = self.roll_rate = 0.0
        self.bias = self.rest = 0.0
        self.zero = 0

    def step(self, accel, gyro, left, right, dt):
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
            return 0.0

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
        speed = 22.0 * tilt + 3.0 * self.tilt_rate + 0.7 * roll + self.roll_rate
        return max(-MAX_SPEED, min(MAX_SPEED, speed))


controller = Balance()


def compute(accel: Accel, gyro: Gyro, left: Count, right: Count, *, dt: float) -> AngularSpeed:
    if dt <= 0 or dt > 0.1:
        controller.reset()
        return 0.0
    return controller.step(accel, gyro, left, right, dt)
