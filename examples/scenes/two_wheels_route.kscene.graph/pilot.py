"""Drive a directed loop from measured pose and speed with one dense policy."""
from math import atan2, exp, isfinite, remainder, tau
from pathlib import Path
import runpy
from typing import NamedTuple

BodyQuaternion = tuple
Angle = float
KINETICA_LAYERS = (7, 24, 16, 2)
KINETICA_WEIGHT_TEST = True
project = runpy.run_path(str(Path(__file__).with_name("route.py")))["project"]


policy = runpy.run_path(str(Path(__file__).with_name("policy.py")), init_globals={
    "KINETICA_LAYERS": KINETICA_LAYERS,
    "KINETICA_WEIGHT_MODE": globals().get("KINETICA_WEIGHT_MODE", "trained"),
})
KINETICA_WEIGHTS = policy["KINETICA_WEIGHTS"]
KINETICA_WEIGHT_ID = policy["KINETICA_WEIGHT_ID"]
previous = None
yaw_rate = 0.


class Stick(NamedTuple):
    throttle: float
    turn: float


def compute(pos_x: float, pos_z: float, attitude: BodyQuaternion, speed_mps: float,
            yaw_bias: Angle, *, dt: float) -> Stick:
    global previous, yaw_rate, kinetica_frame
    if not 0 < dt <= .1 or not all(map(isfinite, (pos_x, pos_z, *attitude, speed_mps, yaw_bias))):
        previous, yaw_rate, kinetica_frame = None, 0., None
        return Stick(0., 0.)
    w, i, j, k = attitude
    yaw = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
    if previous is not None:
        yaw_rate += (1-exp(-dt/.05))*(remainder(yaw-previous, tau)/dt-yaw_rate)
    previous = yaw
    d, ux, uz, curve, ahead = project(pos_x, pos_z)
    a = remainder(yaw + yaw_bias - atan2(uz, ux), tau)
    command, kinetica_frame = policy["infer"](d, a, curve, ahead, speed_mps, yaw_rate)
    return Stick(*command)
