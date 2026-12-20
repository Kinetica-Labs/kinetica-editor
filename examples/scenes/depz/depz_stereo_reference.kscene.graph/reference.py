"""Advance on the preloaded local route. The cube displays this very same setpoint."""
from math import atan2, hypot, remainder, tau
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = float
Position = tuple
KINETICA_PATHS = True
Route = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                           "depz_balance_memory.kscene.graph" / "route.py"))["Route"]
route = Route()


class Reference(NamedTuple):
    bearing: Angle
    range_m: float
    marker: Position
    waypoint: float
    lap: float


def compute(x_m: float, z_m: float, yaw: Angle, *, dt: float) -> Reference:
    global route, kinetica_paths
    if not 0 < dt <= .1:
        route = Route()
    gx, gz = route.target(x_m, z_m)
    dx, dz = gx - x_m, gz - z_m
    kinetica_paths = {"moving": route.lines, "selected": [[(x_m, z_m), (gx, gz)]]}
    return Reference(remainder(atan2(dz, dx) - yaw, tau), hypot(dx, dz), (gx, 1.06, gz),
                     float(route.index + 1), float(route.lap))
