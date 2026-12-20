"""Estimate axle position from rolling distance, body attitude and correlated GNSS fixes."""
from math import atan2, cos, exp, hypot, isfinite, pi, remainder, sin, sqrt
from typing import NamedTuple

Position = BodyQuaternion = tuple
Angle = float
LidarScan = dict
RADIUS = .30
CORRELATION_S = 1.
WALL_HEADING = True


class Location(NamedTuple):
    pos_x: float
    pos_z: float


def heading(q):
    w, x, y, z = q
    return atan2(2*(x*z-w*y), 1-2*(y*y+z*z))


def wall_yaw(ranges, attitude):
    # Fit lines to overlapping windows of returns in an axis-aligned building.
    # The orientation of a line does not depend on the scanner's translation.
    w, x, y, z = attitude
    level = sqrt(max(0., 1.-(2*(x*y+w*z))**2))
    yaw = heading(attitude)
    c, s = cos(yaw), sin(yaw)
    points = []
    for i, r in enumerate(ranges):
        angle = 2*pi*i/len(ranges) - pi
        f, p = r*cos(angle)*level, -r*sin(angle)
        points.append((c*f-s*p, s*f+c*p) if .15 <= r < 12. else None)
    total = weight = 0.
    for start in range(0, len(points)-21, 3):
        span = points[start:start+22]
        if None in span:
            continue
        xs, zs = zip(*span)
        cx, cz = sum(xs)/len(xs), sum(zs)/len(zs)
        xx = sum((a-cx)**2 for a in xs)
        zz = sum((b-cz)**2 for b in zs)
        xz = sum((a-cx)*(b-cz) for a, b in span)
        direction = remainder(.5*atan2(2*xz, xx-zz), pi/2)
        gap = hypot(xx-zz, 2*xz)
        if abs(direction) < .18 and gap > .97*(xx+zz) and xx+zz > .15:
            confidence = min(2., gap)
            total += confidence*direction
            weight += confidence
    return -total/weight if weight > 2 else None


class Localizer:
    """EKF state: x, z, heading correction, GNSS drift x and z."""
    def __init__(self, fix, yaw, phase):
        self.state = [fix[0], fix[2], 0., 0., 0.]
        self.p = [[0.]*5 for _ in range(5)]
        # No surveyed start. The initial fix observes position + drift.
        for i in (0, 1):
            self.p[i][i] = self.p[i+3][i+3] = .04
            self.p[i][i+3] = self.p[i+3][i] = -.04
        self.p[2][2] = .04**2
        self.last = fix[0], fix[2]
        self.yaw, self.phase = yaw, phase
        self.age = self.dx = self.dz = self.count = 0.
        self.variance = .04
        self.stamp = -1

    def predict(self, yaw, phase, dt):
        distance = -RADIUS*(phase-self.phase)
        turn = atan2(sin(yaw-self.yaw), cos(yaw-self.yaw))
        mid = self.yaw + .5*turn + self.state[2]
        self.phase, self.yaw = phase, yaw
        dx, dz = distance*cos(mid), distance*sin(mid)
        self.state[0] += dx
        self.state[1] += dz
        self.dx += dx
        self.dz += dz
        self.age += dt
        # F P F^T for the nonzero heading derivatives of the displacement.
        p = self.p
        for j in range(5):
            p[0][j] -= dz*p[2][j]
            p[1][j] += dx*p[2][j]
        for row in p:
            row[0] -= dz*row[2]
            row[1] += dx*row[2]
        slip = .007**2*abs(distance) + .001**2*dt
        p[0][0] += slip
        p[1][1] += slip
        p[2][2] += .007**2*dt

    def observe(self, residual, cross, variance):
        for i in range(5):
            gain = cross[i]/variance
            self.state[i] += gain*residual
            for j in range(5):
                self.p[i][j] -= gain*cross[j]

    def align(self, scan, attitude):
        if not WALL_HEADING or scan["sample_ns"] <= self.stamp:
            return
        self.stamp = scan["sample_ns"]
        correction = wall_yaw(scan["ranges"], attitude)
        if correction is not None:
            self.observe(correction-self.state[2], self.p[2][:], self.p[2][2]+.012**2)

    def update(self, fix):
        # Position ports repeat the last 30 Hz sample between receiver ticks.
        if fix == self.last:
            return
        rho = exp(-self.age/CORRELATION_S)
        ex, ez = fix[0]-self.last[0]-self.dx, fix[1]-self.last[1]-self.dz
        # For stationary AR(1) wander Var(b[k]-b[k-1]) = 2*(1-rho)*sigma^2.
        sample = min(.25, (ex*ex+ez*ez)/(4*(1-rho)))
        self.count += 1
        self.variance += (sample-self.variance)/min(self.count, 90)
        self.last = fix
        self.age = self.dx = self.dz = 0.
        p = self.p
        for i in (3, 4):
            self.state[i] *= rho
            for j in range(5):
                p[i][j] *= rho
                p[j][i] *= rho
            p[i][i] += (1-rho*rho)*self.variance
        for axis, value in enumerate(fix):
            drift = axis + 3
            residual = value - self.state[axis] - self.state[drift]
            cross = [row[axis]+row[drift] for row in p]
            self.observe(residual, cross, cross[axis]+cross[drift]+.001**2)


tracker = None


def compute(fix: Position, attitude: BodyQuaternion, wheel: Angle, pitch: Angle, scan: LidarScan,
            *, dt: float) -> Location:
    global tracker
    if not all(map(isfinite, (*fix, *attitude, wheel, pitch))):
        raise ValueError("Invalid navigation sample")
    yaw = heading(attitude)
    phase = wheel + pitch  # Encoder angles are relative to the tilting chassis.
    if tracker is None or not 0 < dt <= .1:
        tracker = Localizer(fix, yaw, phase)
    else:
        tracker.predict(yaw, phase, dt)
        tracker.update((fix[0], fix[2]))
    tracker.align(scan, attitude)
    return Location(*tracker.state[:2])
