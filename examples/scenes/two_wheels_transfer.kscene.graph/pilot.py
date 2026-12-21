"""Scatter physical beams onto the trained angular grid without inventing returns."""
import runpy
from pathlib import Path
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


def calibrated(scan):
    ranges = scan["ranges"]
    n = len(ranges)
    fov = scan.get("fov_h_deg", 0.)
    if n < 2 or n != scan.get("rays_h") or not 0 < fov <= 360:
        return dict(scan, ranges=[])
    # Grid index 30 is the forward beam. A full sweep excludes the final endpoint.
    step = fov / (n if fov == 360 else n-1)
    grid = [-1.]*61
    for i, r in enumerate(ranges):
        angle = i*step-fov/2
        if -90 <= angle <= 90 and r > 0:
            j = 30+round(angle/3)
            if grid[j] < 0 or r < grid[j]:
                grid[j] = r
    return dict(scan, ranges=grid, rays_h=61, fov_h_deg=180.)


def compute(scan: LidarScan, attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Stick:
    global kinetica_frame
    axes = step(calibrated(scan), attitude, speed_mps, dt=dt)
    kinetica_frame = step.__globals__["kinetica_frame"]
    return Stick(*axes)
