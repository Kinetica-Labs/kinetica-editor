"""Advance on the preloaded local route. The cube displays this very same setpoint."""
from math import atan2, hypot, remainder, tau
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = float
Position = tuple
KINETICA_PATHS = True
survey = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            "depz_balance_memory.kscene.graph" / "route.py"))
Route, points = survey["Route"], survey["POINTS"]
route = Route()


class Reference(NamedTuple):
    bearing: Angle
    range_m: float
    marker: Position
    waypoint: float
    lap: float
    seen: float
    to_face_m: float
    lateral_m: float
    course: Angle
    offset_m: float


class FaceMemory:
    """Retain a crossing in route coordinates while it leaves the camera frustum."""
    def __init__(self):
        self.face = self.pending = self.previous = None

    def locate(self, active, x, z, a, b):
        for count in range(3):
            index = (active + count) % len(points)
            u, v = points[index-1]
            dx, dz = points[index][0] - u, points[index][1] - v
            length = hypot(dx, dz)
            c, s = dx/length, dz/length
            lo, hi = sorted((-(p[0]-u)*s+(p[2]-v)*c for p in (a, b)))
            along = ((a[0]+b[0])*.5-u)*c + ((a[2]+b[2])*.5-v)*s
            distance = along - (x-u)*c - (z-v)*s
            if (.03 < along < length+.03 and .58 < distance < 1.69
                    and hi-lo > .12 and lo < .13 and hi > -.13):
                # The left image loses its leftmost columns to the disparity search.
                # Estimate centre from the visible edge for partially clipped faces.
                offset = min(.36, max(-.36, hi - max(.34, .5*(hi-lo))))
                return (index, u+along*c, v+along*s, c, s, offset)
        return None

    def observe(self, route, x, z, yaw, a, b):
        # Require two different stereo observations of the same crossing.
        if not self.face and (a, b) != self.previous:
            self.previous = a, b
            hit = self.locate(route.index, x, z, a, b) if a != b else None
            old, self.pending = self.pending, hit
            if (hit and old and hit[0] == old[0]
                    and hypot(hit[1]-old[1], hit[2]-old[2]) < .14):
                self.face = hit
        if self.face:
            index, u, v, c, s, offset = self.face
            d = (u-x)*c + (v-z)*s
            lateral = (z-v)*c - (x-u)*s
            if -1.48 < d < 2.1 and abs(lateral) < 1.75:
                end_x, end_z = points[index]
                # A blocked waypoint can be passed abeam without driving into it.
                if (x-end_x)*c + (z-end_z)*s >= 0 and (index-route.index) % len(points) < 3:
                    if index+1 >= len(points) or index < route.index:
                        route.lap += 1
                    route.index = (index+1) % len(points)
                return 1., d, lateral, remainder(atan2(s, c)-yaw, tau), offset
            self.face = self.pending = None
        return 0., 0., 0., 0., 0.


memory = FaceMemory()


def compute(x_m: float, z_m: float, yaw: Angle, edge_a: Position, edge_b: Position,
            *, dt: float) -> Reference:
    global route, memory, kinetica_paths
    if not 0 < dt <= .1:
        route = Route()
        memory = FaceMemory()
    context = memory.observe(route, x_m, z_m, yaw, edge_a, edge_b)
    gx, gz = route.target(x_m, z_m)
    dx, dz = gx - x_m, gz - z_m
    kinetica_paths = {"moving": route.lines, "selected": [[(x_m, z_m), (gx, gz)]]}
    return Reference(remainder(atan2(dz, dx) - yaw, tau), hypot(dx, dz), (gx, 1.06, gz),
                     float(route.index + 1), float(route.lap), *context)
