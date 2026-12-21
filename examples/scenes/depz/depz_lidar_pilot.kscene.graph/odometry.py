"""Axle odometry with a heading correction for orthogonal indoor walls."""
from math import atan2, cos, hypot, pi, remainder, sin, tau
from statistics import median
from typing import NamedTuple

Angle = float
BodyQuaternion = tuple
LidarScan = dict
RADIUS_M = .30


class Pose(NamedTuple):
    x_m: float
    z_m: float
    yaw: Angle


def heading_error(scan, yaw, pitch):
    # The start frame is aligned with the dominant building axes. No wall
    # coordinates or simulator poses are available. Ignore short, curved returns.
    if len(scan["ranges"]) != 61:
        return 0.
    points = []
    for i, r in enumerate(scan["ranges"]):
        a = (30-i)*pi/60
        points.append((r*cos(a)*cos(pitch), r*sin(a)) if .15 <= r <= 4.5 else None)
    estimates = []
    for i in range(0, len(points)-8, 3):
        window = points[i:i+9]
        if None in window:
            continue
        x, z = window[0]
        dx, dz = window[-1][0]-x, window[-1][1]-z
        length = hypot(dx, dz)
        if length < .75 or max(abs((u-x)*dz-(v-z)*dx) for u, v in window) > .065*length:
            continue
        angle = remainder(atan2(dz, dx)+yaw, pi/2)
        if abs(angle) < .10:
            estimates.append(angle)
    return median(estimates) if estimates else 0.


x = z = yaw = bias = 0.
previous = None
stamp = -1


def compute(wheel: Angle, pitch: Angle, attitude: BodyQuaternion, scan: LidarScan, *, dt: float) -> Pose:
    global x, z, yaw, previous, bias, stamp
    w, i, j, k = attitude
    heading = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
    if previous is None or not 0. < dt <= .1:
        x = z = bias = 0.
        stamp, previous = -1, None
    if stamp < scan["sample_ns"]:
        stamp = scan["sample_ns"]
        bias -= .12*heading_error(scan, heading+bias, pitch)
    heading = remainder(heading+bias, tau)
    angle = wheel + pitch
    if previous is not None:
        distance = -RADIUS_M * (angle-previous)
        mid = yaw + .5*remainder(heading-yaw, tau)
        x += distance*cos(mid)
        z += distance*sin(mid)
    previous, yaw = angle, heading
    return Pose(x, z, heading)
