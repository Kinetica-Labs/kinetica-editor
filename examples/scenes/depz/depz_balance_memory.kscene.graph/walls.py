"""A bounded planar map of stereo wall segments and an odom-to-map transform."""
from math import atan2, cos, hypot, sin
from typing import NamedTuple

import numpy as np


class Wall(NamedTuple):
    x: float
    z: float
    angle: float
    half: float


def segments(points):
    """Neighbouring image columns that lie on a well-supported straight surface."""
    if len(points) < 12:
        return
    p = np.asarray(points)
    gaps = np.flatnonzero(np.sum(np.diff(p, axis=0)**2, axis=1) > .16**2)
    for part in np.split(p, gaps+1):
        if len(part) < 12:
            continue
        centre = part.mean(axis=0)
        r = part-centre
        variance, axes = np.linalg.eigh(r.T @ r / len(part))
        if variance[0] > .025**2 or variance[1] < .20**2:
            continue
        tangent = axes[:,1]
        t = r @ tangent
        lo, hi = float(t.min()), float(t.max())
        x, z = centre + .5*(lo+hi)*tangent
        yield Wall(float(x), float(z), atan2(*tangent[::-1]), .5*(hi-lo))


def rotate(x, z, angle):
    c, s = cos(angle), sin(angle)
    return c*x-s*z, s*x+c*z


def overlap(anchor, observation):
    """Match finite, unoriented segments. A wall cannot constrain along-wall travel."""
    da = anchor.angle-observation.angle
    da = .5*atan2(sin(2*da), cos(2*da))
    if abs(da) > .07:
        return None
    dx, dz = rotate(anchor.x-observation.x, anchor.z-observation.z, -anchor.angle)
    if abs(dz) > .16 or abs(dx) > anchor.half+observation.half-.20:
        return None
    return da, dz


class WallMap:
    def __init__(self):
        self.anchors = []
        self.dx = self.dz = self.angle = 0.
        self.matches = 0
        self.previous = None

    def pose(self, x, z):
        a, b = rotate(x,z,self.angle)
        return a+self.dx, b+self.dz

    def correct_motion(self, x, z, ex, ez, heading_error):
        """Apply a bounded visual innovation about the axle at capture time."""
        # Keep the encoder/IMU prediction dominant, especially for short-baseline yaw.
        px, pz = self.pose(x+.10*ex, z+.10*ez)
        self.angle += .04*heading_error
        a, b = rotate(x, z, self.angle)
        self.dx, self.dz = px-a, pz-b

    def observe(self, points, x, z, yaw):
        """Correct only across walls and about the axle. Reject ambiguous matches."""
        if self.previous is not None:
            a, b, h = self.previous
            if hypot(x-a,z-b) < .045 and abs(sin(.5*(yaw-h))) < .035:
                return
        self.previous = x, z, yaw
        px, pz = self.pose(x,z)
        tx = tz = turn = 0.
        count = headings = 0
        for wall in segments(points):
            u, v = rotate(wall.x,wall.z,self.angle)
            obs = Wall(px+u,pz+v,wall.angle+self.angle,wall.half)
            pairs = [(ref, overlap(ref,obs)) for ref in self.anchors]
            pairs = [(ref, residual) for ref, residual in pairs if residual is not None]
            if not pairs:
                self.anchors.append(obs)
                self.anchors = self.anchors[-96:]
            elif len(pairs) == 1:
                ref, (da, distance) = pairs[0]
                # A small rotation about the camera's axle also changes the normal residual.
                normal = -sin(ref.angle), cos(ref.angle)
                normal_shift = distance - da*(v*sin(ref.angle)+u*cos(ref.angle))
                tx += normal[0]*normal_shift
                tz += normal[1]*normal_shift
                # Short fragments have a noisy tangent. A single biased tangent
                # would otherwise rotate all future travel about the axle.
                if min(ref.half, wall.half) >= .60:
                    turn += da
                    headings += 1
                count += 1
        if count:
            self.matches += count
            if headings:
                self.angle += .04*max(-.025,min(.025,turn/headings))
            a, b = rotate(x,z,self.angle)
            gain = .08/max(count,hypot(tx,tz)/.05)
            self.dx, self.dz = px-a+gain*tx, pz-b+gain*tz
