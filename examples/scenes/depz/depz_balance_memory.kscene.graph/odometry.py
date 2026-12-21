"""Continuous axle odometry in the start frame. Y is up, +X is forward."""
from math import atan2, cos, sin
from typing import NamedTuple

Angle = float
BodyQuaternion = tuple
RADIUS_M = .30


class Pose(NamedTuple):
    x_m: float
    z_m: float
    yaw: Angle


x = z = yaw = 0.
previous = None


def compute(wheel: Angle, pitch: Angle, attitude: BodyQuaternion, *, dt: float) -> Pose:
    global x, z, yaw, previous
    w, i, j, k = attitude
    heading = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
    # Encoders measure wheel rotation relative to the tilting body.
    angle = wheel + pitch
    if previous is None or dt <= 0.:
        x = z = 0.
    else:
        distance = -RADIUS_M * (angle-previous)
        mid = yaw + .5*atan2(sin(heading-yaw), cos(heading-yaw))
        x += distance*cos(mid)
        z += distance*sin(mid)
    previous, yaw = angle, heading
    return Pose(x, z, heading)
