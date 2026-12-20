"""Expose the original tunnel policy as driver A with its live inspector data."""
from pathlib import Path
import runpy
from typing import NamedTuple

LidarScan = dict
BodyQuaternion = tuple
KINETICA_LAYERS = (7, 24, 16, 2)
KINETICA_WEIGHT_TEST = True
source = Path(__file__).resolve().parents[1]/"two_wheels_tunnel.kscene.graph"/"pilot.py"
pilot = runpy.run_path(str(source), init_globals={
    "KINETICA_WEIGHT_MODE":globals().get("KINETICA_WEIGHT_MODE","trained"),
})
KINETICA_WEIGHTS = pilot["KINETICA_WEIGHTS"]
KINETICA_WEIGHT_ID = pilot["KINETICA_WEIGHT_ID"]
step = pilot["compute"]


class Stick(NamedTuple):
    throttle: float
    turn: float


def compute(scan: LidarScan, attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Stick:
    global kinetica_frame
    axes = step(scan, attitude, speed_mps, dt=dt)
    kinetica_frame = step.__globals__["kinetica_frame"]
    return Stick(*axes)
