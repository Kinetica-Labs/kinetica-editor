"""Plan a short visible leg. Only the neural pilot converts it into stick commands."""
from math import atan2, cos, hypot, pi, remainder, sin, tau
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = float
Position = tuple
LidarScan = dict
KINETICA_PATHS = True
folder = Path(__file__).resolve().parents[1]
Route = runpy.run_path(str(folder / "depz_balance_memory.kscene.graph" / "route.py"))["Route"]
grid = runpy.run_path(str(folder / "depz_balance_live.kscene.graph" / "navigate.py"))
cell, clear, plan = grid["cell"], grid["clear"], grid["plan"]
CELL = grid["CELL"]
DISK = [(i, j) for i, j in grid["DISK"] if hypot(i, j)*CELL <= .50]


class Goal(NamedTuple):
    bearing: Angle
    distance: float
    marker: Position
    waypoint: float
    lap: float
    detour: float


class Guidance:
    def __init__(self):
        self.route = Route()
        self.latest = -1
        self.hits = {}
        self.blocked = set()

    def observe(self, x, z, yaw, pitch, scan):
        if scan["sample_ns"] <= self.latest:
            return
        self.latest = scan["sample_ns"]
        c, s = cos(yaw), sin(yaw)
        for i, r in enumerate(scan["ranges"]):
            if not .15 <= r < 3.:
                continue
            angle = (30-i)*pi/60
            forward = r*cos(angle)*cos(pitch) - .595*sin(pitch)
            right = r*sin(angle)
            p = cell(x+c*forward-s*right, z+s*forward+c*right)
            self.hits[p] = self.latest
        self.hits = {p: t for p, t in self.hits.items() if self.latest-t < 4_000_000_000}
        self.blocked = {(a+i, b+j) for a, b in self.hits for i, j in DISK}

    def next_point(self, x, z):
        target = self.route.target(x, z, lambda u, v: cell(u, v) in self.blocked)
        start, end = cell(x, z), cell(*target)
        if start not in self.blocked and clear(start, end, self.blocked):
            return target, False
        path = plan(start, end, self.blocked)
        for p in reversed(path):
            if clear(start, p, self.blocked):
                return (p[0]*CELL, p[1]*CELL), True
        return (x, z), True


guide = Guidance()


def compute(x_m: float, z_m: float, yaw: Angle, pitch: Angle, scan: LidarScan, *, dt: float) -> Goal:
    global guide, kinetica_paths
    if not 0 < dt <= .1:
        guide = Guidance()
    guide.observe(x_m, z_m, yaw, pitch, scan)
    (x, z), detour = guide.next_point(x_m, z_m)
    kinetica_paths = {"moving": guide.route.lines, "selected": [[(x_m, z_m), (x, z)]]}
    return Goal(remainder(atan2(z-z_m, x-x_m)-yaw, tau), hypot(x-x_m, z-z_m),
                (x, 1.12, z), float(guide.route.index+1), float(guide.route.lap), float(detour))
