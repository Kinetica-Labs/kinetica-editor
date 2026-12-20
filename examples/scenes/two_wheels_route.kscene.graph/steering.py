"""Close the yaw-rate loop and integrate a bounded IMU-relative heading reference."""
from math import atan2, exp, isfinite, remainder, tau
from os import environ

COURSE_GAIN = 2.
RATE_GAIN = .20
MAX_ERROR = .18
OPEN_RATE = .89
CORRIDOR_RATE = 1.08


class Steering:
    # Empirical yaw per stick unit at cruise. Wheel speed limits assume pure rolling.
    def __init__(self, corridor, mode=None):
        self.mode = mode or environ.get("KE_ROUTE_YAW", "course")
        if self.mode not in ("direct", "rate", "course"):
            raise ValueError("Expected direct, rate or course for KE_ROUTE_YAW")
        self.scale = CORRIDOR_RATE if corridor else OPEN_RATE
        self.reset()

    def reset(self):
        self.previous = self.target = None
        self.request = self.rate = self.error = 0.

    def command(self, throttle, turn, attitude, pitch, dt):
        if (not 0 < dt <= .1 or abs(pitch) > .85 or not all(map(isfinite, (throttle, turn, pitch)))
                or (throttle == 0 and turn == 0)):
            self.reset()
            return 0.
        turn = max(-1., min(1., turn))
        if self.mode == "direct":
            return turn
        w, x, y, z = attitude
        norm = w*w+x*x+y*y+z*z
        if not .95 < norm < 1.05:
            self.reset()
            return 0.
        # Positive is right (+X toward +Z), as in the lane estimator.
        yaw = atan2(2*(x*z-w*y), norm-2*(y*y+z*z))
        if self.previous is None:
            self.target = yaw
        else:
            delta = remainder(yaw-self.previous, tau)
            self.rate += (1-exp(-dt/.05))*(delta/dt-self.rate)
            # Integrate the request that was active over the elapsed interval.
            if self.mode == "course":
                error = remainder(self.target + dt*self.request - yaw, tau)
                self.error = max(-MAX_ERROR, min(MAX_ERROR, error))
                self.target = remainder(yaw+self.error, tau)
        self.previous = yaw
        self.request = self.scale*turn
        desired = self.request + COURSE_GAIN*self.error
        return max(-1., min(1., turn+RATE_GAIN*(desired-self.rate)))
