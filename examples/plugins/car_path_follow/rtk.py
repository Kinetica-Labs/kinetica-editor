"""Correct wheel odometry and observe lateral slip from independent antenna fixes."""
import math


class RtkOdometry:
    # Two missed updates at 7 Hz switch the follower back to wheel feedback.
    MAX_AGE_NS = 300_000_000
    MAX_CORRECTION = .08  # metres per fix, also during reacquisition

    def __init__(self, sensor, offset):
        self.sensor = sensor
        self.offset = offset
        self.stamp = None
        self.lateral = 0.0
        self.clipped = False

    def fresh(self, now):
        return (self.stamp is not None and now is not None
                and -1_000_000 <= now - self.stamp <= self.MAX_AGE_NS)

    def update(self, car, fix, now):
        """Apply each fresh fix once. IMU and GNSS use the same sensor clock."""
        stamp = fix.get("sample_ns")
        pos, vel = fix.get("position"), fix.get("velocity")
        if (fix.get("problem") or not isinstance(stamp, (int, float)) or now is None or stamp < 0
                or not -1_000_000 <= now - stamp <= self.MAX_AGE_NS
                or (self.stamp is not None and stamp <= self.stamp)
                or not all(isinstance(row, (list, tuple)) and len(row) == 3 for row in (pos, vel))
                or not all(isinstance(v, (int, float)) and math.isfinite(v)
                           for v in (pos[0], pos[2], vel[0], vel[2]))):
            return

        age = max(0., (now - stamp) * 1e-9)
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        ox, oz = self.offset
        # Extrapolate the antenna to the current tick before removing its rotated lever arm.
        dx = pos[0] + age * vel[0] - (c * ox + s * oz) - car.x
        dz = pos[2] + age * vel[2] - (c * oz - s * ox) - car.z
        distance = math.hypot(dx, dz)
        if not math.isfinite(distance):
            return
        clipped = distance > self.MAX_CORRECTION
        interval = (stamp - self.stamp) * 1e-9 if self.stamp is not None else 0.
        # After a full position correction the next innovation is the wheel drift over one interval.
        # Its leftward component estimates slip without differentiating the absolute yaw.
        if not (clipped or self.clipped) and .05 <= interval <= .30:
            slip = max(-.18, min(.18, (-s * dx - c * dz) / interval))
            self.lateral += -math.expm1(-interval / .60) * (slip - self.lateral)
        else:
            self.lateral = 0.
        self.stamp, self.clipped = stamp, clipped
        gain = self.MAX_CORRECTION / distance if clipped else 1.
        car.x += gain * dx
        car.z += gain * dz
