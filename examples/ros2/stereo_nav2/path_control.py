"""Convert a directed Nav2 polyline to the observations used by the route policy."""
import math

import numpy as np


class Route:
    def __init__(self, points):
        xy = np.asarray(points, dtype=float)
        if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 2 or not np.isfinite(xy).all():
            raise ValueError("Expected a finite path of XY points")
        self.xy = xy[np.r_[True, np.any(np.diff(xy, axis=0) != 0., axis=1)]]
        if len(self.xy) < 2:
            raise ValueError("Empty route")
        self.delta = np.diff(self.xy, axis=0)
        self.length = np.linalg.norm(self.delta, axis=1)
        self.arc = np.r_[0., self.length.cumsum()]

    def point(self, s):
        return np.array([np.interp(s, self.arc, col) for col in self.xy.T])

    def bend(self, s):
        # Fit over several grid cells, not the jagged turn of one 5 cm cell.
        p = self.point(s)
        u, v = p-self.point(s-.35), self.point(s+.35)-p
        a, b = math.hypot(*u), math.hypot(*v)
        if min(a, b) < .09:
            return 0.
        turn = math.atan2(u[1]*v[0]-u[0]*v[1], u @ v)
        return max(-1.25, min(1.25, 2*turn/(a+b)))

    def observe(self, x, y, yaw):
        difference = (x, y)-self.xy[:-1]
        fraction = np.clip((difference*self.delta).sum(axis=1)/self.length**2, 0., 1.)
        residual = difference-fraction[:, None]*self.delta
        idx = np.argmin((residual**2).sum(axis=1))
        s = self.arc[idx]+fraction[idx]*self.length[idx]
        dx, dy = self.point(s+.35)-self.point(s-.35)
        # ROS positive Y is left. The learned lateral offset and turn are positive right.
        angle = math.atan2(dy, dx)
        ex, ey = residual[idx]
        offset = ex*math.sin(angle)-ey*math.cos(angle)
        return float(offset), math.remainder(angle-yaw, math.tau), self.bend(s), self.bend(s+.20)


def clear_ahead(cells, info, odom, speed, *, pivot=False):
    """Check the stopping distance on the already footprint-inflated costmap."""
    origin = info.origin.position
    distance = 0. if pivot else stopping_distance(speed)
    steps = max(1, math.ceil(distance/(.5*info.resolution)))
    c, s = math.cos(odom.yaw), math.sin(odom.yaw)
    for k in range(steps+1):
        d = distance*k/steps
        j = math.floor((odom.x+d*c-origin.x)/info.resolution)
        i = math.floor((odom.y+d*s-origin.y)/info.resolution)
        if not (0 <= i < info.height and 0 <= j < info.width and 0 <= cells[i, j] < 99):
            return False
    return True


def stopping_distance(speed):
    return .10+.25*abs(speed)+speed**2/(2*.8)
