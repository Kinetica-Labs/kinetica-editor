"""Pitch and wheel state from the roof-mounted MPU-6050 and two quadrature counters."""
import os
from math import atan2, cos, pi, sin
from typing import NamedTuple

Accel = Gyro = tuple
Count = int
Angle = AngularSpeed = float
METHOD = "ekf"  # complementary, kalman, ekf
G = 9.81
RADIUS = 0.30
HEIGHT = 0.36 + 0.19  # axle to IMU, metres
RAD_PER_TICK = 2 * pi / (4 * 1024)


class State(NamedTuple):
    pitch: Angle
    pitch_rate: AngularSpeed
    wheel: Angle
    wheel_rate: AngularSpeed
    speed_mps: float


class Observer:
    def __init__(self):
        self.elapsed = self.rest_y = self.rest_z = self.bias = 0.0
        self.pitch = self.rate = self.wheel = self.speed = 0.0
        self.zero = 0
        self.pp, self.pb, self.bb = 3e-6, 0.0, 1e-8

    def correct(self, dt, innovation, jacobian, variance):
        # Two states: pitch and gyro bias. F = [[1, -dt], [0, 1]], H = [jacobian, 0].
        pp = self.pp - 2 * dt * self.pb + dt*dt * self.bb + 1e-6 * dt
        pb = self.pb - dt * self.bb
        bb = self.bb + 1e-10 * dt
        scale = jacobian / (jacobian * jacobian * pp + variance)
        kp, kb = pp * scale, pb * scale
        self.pitch += kp * innovation
        self.bias += kb * innovation
        self.pp = pp * (1 - kp * jacobian)
        self.pb = pb * (1 - kp * jacobian)
        self.bb = bb - kb * jacobian * pb

    def step(self, accel, gyro, ticks, dt):
        ax, ay, az = accel
        if self.elapsed < 1.25:
            self.elapsed += dt
            self.rest_y += ay * dt
            self.rest_z += az * dt
            self.bias += gyro[0] * dt
            if self.elapsed >= 1.25:
                self.rest_y /= self.elapsed
                self.rest_z /= self.elapsed
                self.bias /= self.elapsed
                self.zero = ticks
            return State(0, 0, 0, 0, 0)

        wheel = (ticks - self.zero) * 0.5 * RAD_PER_TICK
        rate = gyro[0] - self.bias
        alpha = dt / (0.0272 + dt)
        pitch_acc = (rate - self.rate) * alpha / dt
        wheel_acc = ((wheel - self.wheel) / dt - self.speed) * alpha / dt
        self.rate += pitch_acc * dt
        self.speed += wheel_acc * dt
        self.wheel = wheel
        self.pitch += rate * dt
        valid = (0.8 * G)**2 < ax*ax + ay*ay + az*az < (1.2 * G)**2
        angle = atan2(ay, az) - atan2(self.rest_y, self.rest_z)
        if METHOD == "complementary":
            if valid:
                error = sin(angle - self.pitch)
                self.bias -= 0.01 * error * dt
                self.pitch += 0.23 * error * dt
        elif METHOD == "kalman":
            self.correct(dt, sin(angle - self.pitch), 1.0, 0.001 if valid else 1e6)
        elif METHOD == "ekf":
            # Planar rolling: the encoder rotates relative to the chassis. Local
            # forward force includes the tangential acceleration of the roof.
            a = -RADIUS * (wheel_acc + pitch_acc)
            s, c = sin(self.pitch), cos(self.pitch)
            predicted = G*s + a*c - HEIGHT*pitch_acc
            residual = ay - self.rest_y - predicted
            variance = 0.06 + (0.28 * residual)**2 if valid else 1e6
            self.correct(dt, residual, G*c - a*s, variance)
        else:
            raise ValueError(METHOD)
        return State(self.pitch, self.rate, self.wheel, self.speed, -RADIUS * (self.speed + self.rate))


native = globals().get("KINETICA_LIBRARY") and os.environ.get("KE_SPRINT_PYTHON") != "1"
if native:
    from kinetica._sprint import AxleObserver
    observer = AxleObserver(KINETICA_LIBRARY, METHOD)
else:
    observer = Observer()


def compute(accel: Accel, gyro: Gyro, left: Count, right: Count, *, dt: float) -> State:
    global observer
    if native:
        return State(*observer.step(accel, gyro, left + right, dt))
    if dt <= 0 or dt > 0.1:
        observer = Observer()
        return State(0, 0, 0, 0, 0)
    return observer.step(accel, gyro, left + right, dt)
