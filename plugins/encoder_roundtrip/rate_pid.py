"""Discrete angular-rate PID with filtered derivative on measurement."""
import math


class RatePID:
    def __init__(self, kp, ki, kd, maximum, derivative_time=0.065):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.maximum = maximum
        self.derivative_time = derivative_time
        self.integral = 0.0
        self.previous = None
        self.derivative = 0.0

    def reset(self, measured=None):
        self.integral = 0.0
        self.previous = measured
        self.derivative = 0.0

    def update(self, target, measured, dt, feedforward=0.0):
        error = target - measured
        if dt > 0 and self.previous is not None and self.kd:
            alpha = -math.expm1(-dt / self.derivative_time)
            acceleration = (measured - self.previous) / dt
            self.derivative += alpha * (acceleration - self.derivative)
        self.previous = measured
        base = feedforward + self.kp * error - self.kd * self.derivative
        increment = self.ki * error * dt
        unsaturated = base + self.integral
        # Integrate when there is actuator headroom or when the error unwinds
        # the stored output. A large turn cannot accumulate a braking delay.
        if (increment > 0 and unsaturated < self.maximum
                or increment < 0 and unsaturated > -self.maximum):
            low = max(-0.22, -self.maximum - base)
            high = min(0.22, self.maximum - base)
            if low <= high:
                candidate = self.integral + increment
                self.integral = max(low, min(high, candidate))
            else:
                self.integral = max(-0.22, min(0.22, self.integral + increment))
        return max(-self.maximum, min(self.maximum, base + self.integral))
