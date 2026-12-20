"""Estimate axle position from rolling distance, body attitude and correlated GNSS fixes."""
from math import atan2, cos, exp, hypot, isfinite, pi, remainder, sin, sqrt
from typing import NamedTuple

Position = BodyQuaternion = tuple
Angle = float
Count = int
LidarScan = dict
RADIUS = .30
CORRELATION_S = 1.
WALL_HEADING = True


class Location(NamedTuple):
    pos_x: float
    pos_z: float
    yaw_bias: Angle


def heading(q):
    w, x, y, z = q
    return atan2(2*(x*z-w*y), 1-2*(y*y+z*z))


def wall_yaw(ranges, attitude, bias=0.):
    # Fit lines to overlapping windows of returns in an axis-aligned building.
    # The orientation of a line does not depend on the scanner's translation.
    w, x, y, z = attitude
    level = sqrt(max(0., 1.-(2*(x*y+w*z))**2))
    yaw = heading(attitude) + bias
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
        self.rest = None
        self.course = None
        self.bad_fixes = 0
        self.noisy = False

    def constrain_rest(self, yaw, left, right, dt):
        # A stationary differential drive cannot accumulate turns. Do not lock
        # the heading from mean wheel speed alone: a pivot also has zero mean.
        if self.rest is None:
            self.rest = (left, right, yaw, 0.)
        l0, r0, initial, age = self.rest
        delta = remainder(yaw-initial, 2*pi)
        if max(abs(left-l0), abs(right-r0)) > 10 or abs(delta) > .008:
            self.rest = None
        elif age + dt >= .40:
            self.state[2] -= delta
            # Consecutive stationary windows share the endpoint. Dropping even
            # one sample per window leaks a fraction of the drift indefinitely.
            self.rest = (left, right, yaw, 0.)
        else:
            self.rest = (l0, r0, initial, age+dt)

    def predict(self, yaw, phase, dt):
        distance = -RADIUS*(phase-self.phase)
        turn = atan2(sin(yaw-self.yaw), cos(yaw-self.yaw))
        raw = self.yaw + .5*turn
        mid = raw + self.state[2]
        if self.course is not None:
            # Signed displacement in the uncorrected IMU frame, including reversals.
            self.course[2] += distance*cos(raw)
            self.course[3] += distance*sin(raw)
            self.course[4] += dt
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
        correction = wall_yaw(scan["ranges"], attitude, self.state[2])
        if correction is not None:
            self.observe(correction, self.p[2][:], self.p[2][2]+.012**2)

    def check_course(self, fix):
        # Use actual GNSS displacements, never positions predicted from this same IMU.
        # A wall alone leaves 90-degree ambiguity. A signed wheel baseline resolves it.
        if self.course is not None:
            x, z, dx, dz, age = self.course
            length = hypot(dx, dz)
            # Course from two noisy fixes needs a baseline long enough to
            # distinguish a real turn from the receiver's correlated wander.
            sigma = sqrt(self.variance) if self.noisy else 0.
            baseline = max(.48, 9*sigma)
            if length < baseline and age < max(4., 6*baseline):
                return
            moved = hypot(fix[0]-x, fix[1]-z)
            if length >= baseline and abs(moved-length) < max(.15, 2*sigma):
                angle = atan2(fix[1]-z, fix[0]-x) - atan2(dz, dx)
                error = remainder(angle-self.state[2], 2*pi)
                heading_var = max(.08**2, 2*sigma**2/length**2)
                if abs(error) > max(.35, 3.5*sqrt(heading_var)):
                    self.state[2] += error
                    self.reanchor(fix)
                else:
                    self.observe(error, self.p[2][:], self.p[2][2]+heading_var)
        self.course = [*fix, 0., 0., 0.]

    def reanchor(self, fix):
        # Break a runaway position/receiver-bias feedback loop. Keep the heading.
        bias = self.state[2]
        self.__init__((fix[0], 0., fix[1]), self.yaw, self.phase)
        self.state[2] = bias

    def update(self, fix):
        # Position ports repeat the last 30 Hz sample between receiver ticks.
        if fix == self.last:
            return
        # A fixed 30 cm gate repeatedly teleports the estimate onto noisy
        # fixes. Scale it to observed scatter, including the startup prior.
        variance = self.variance if self.noisy else 0.
        if self.count < 10:
            variance = max(self.variance, .04)
        if hypot(fix[0]-self.state[0], fix[1]-self.state[1]) > max(.30, 4*sqrt(variance)):
            self.bad_fixes += 1
            self.last = fix
            if self.bad_fixes >= 6:
                baseline = self.course
                self.reanchor(fix)
                self.course = baseline
            self.check_course(fix)
            return
        self.bad_fixes = 0
        rho = exp(-self.age/CORRELATION_S)
        ex, ez = fix[0]-self.last[0]-self.dx, fix[1]-self.last[1]-self.dz
        # For stationary AR(1) wander Var(b[k]-b[k-1]) = 2*(1-rho)*sigma^2.
        sample = min(.25, (ex*ex+ez*ez)/(4*(1-rho)))
        self.count += 1
        self.variance += (sample-self.variance)/min(self.count, 90)
        # Widen the displacement gate only when the nominal 30 cm is
        # inside three standard deviations. Hysteresis avoids chatter.
        if self.count >= 10:
            self.noisy = self.variance > (.08 if self.noisy else .10)**2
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
        self.check_course(fix)


tracker = None


def compute(fix: Position, attitude: BodyQuaternion, wheel: Angle, pitch: Angle, scan: LidarScan,
            left: Count, right: Count,
            *, dt: float) -> Location:
    global tracker
    if not all(map(isfinite, (*fix, *attitude, wheel, pitch))):
        raise ValueError("Invalid navigation sample")
    yaw = heading(attitude)
    phase = wheel + pitch  # Encoder angles are relative to the tilting chassis.
    if tracker is None or not 0 < dt <= .1:
        tracker = Localizer(fix, yaw, phase)
    else:
        tracker.constrain_rest(yaw, left, right, dt)
        tracker.predict(yaw, phase, dt)
        tracker.update((fix[0], fix[2]))
    tracker.align(scan, attitude)
    return Location(*tracker.state[:3])
