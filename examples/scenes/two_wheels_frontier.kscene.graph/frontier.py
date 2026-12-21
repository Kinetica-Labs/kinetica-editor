"""Choose a lidar frontier, then plan to it strictly through observed cells."""
import hashlib
import json
from math import atan2, cos, hypot, isfinite, sin
from pathlib import Path
import runpy
from typing import NamedTuple

Position = BodyQuaternion = tuple
LidarScan = dict
Angle = float
ROOT = Path(__file__).resolve().parent
NAV = runpy.run_path(str(ROOT.parent / "two_wheels_challenge.kscene.graph" / "navigate.py"))
PASSAGES = runpy.run_path(str(ROOT / "passages.py"))
cell, clear, plan = NAV["cell"], NAV["clear"], NAV["plan"]
length = PASSAGES["length"]
CELL = NAV["CELL"]
SEARCH_BATCH = 320
KINETICA_LAYERS = (16, 24, 12, 3)
WEIGHTS = json.loads((ROOT / "model.json").read_text())["layers"]
KINETICA_WEIGHT_ID = hashlib.sha256(json.dumps(WEIGHTS).encode()).hexdigest()
KINETICA_WEIGHTS = [w for w, _ in WEIGHTS]


class UnknownOrBlocked:
    def __init__(self, free):
        self.free = free

    def __contains__(self, point):
        return point not in self.free


class Guidance(NamedTuple):
    error: Angle
    distance_m: float
    final: float
    valid: float
    probe_x: float
    probe_z: float
    p_open: float
    remaining_m: float
    detour_m: float
    choices: float


class Explorer(NAV["Navigator"]):
    def __init__(self, geometric=False):
        super().__init__(clearance=.50, history_s=4, remember=True)
        self.geometric = geometric
        self.last_pose = None

    def reset_map(self):
        super().reset_map()
        self.seen = set()
        self.safe = set()
        self.visited = set()
        self.choice = None
        self.count = 0

    def heading(self, x, z, attitude):
        w, i, j, k = attitude
        return atan2(2*(i*k-w*j), 1-2*(j*j+k*k))

    def update_map(self, scan, x, z, yaw, attitude):
        if not super().update_map(scan, x, z, yaw, attitude):
            return False
        self.seen.update(self.memory.visible_free)
        # The footprint around the axle is the one initially occupied free patch.
        here = cell(x,z)
        self.seen.update((here[0]+i,here[1]+j) for i in range(-2,3) for j in range(-2,3))
        self.seen.difference_update(self.hits)
        self.safe = self.seen.difference(self.blocked)
        self.visited.add(here)
        return True

    def can_drive(self, here, point):
        return clear(here, point, UnknownOrBlocked(self.safe))

    def rank(self, here, target):
        options = PASSAGES["candidates"](here,target,self.safe,self.blocked)
        ranked = []
        for point in options:
            d = length(point,target)*CELL
            if self.geometric:
                layers, p, remaining, detour = None, 1., d, 0.
            else:
                row = PASSAGES["features"](here,target,point,self.safe,self.blocked)
                layers = PASSAGES["predict"](row,WEIGHTS)
                p, remaining, detour = layers[-1]
                remaining, detour = max(d,10*remaining), 10*detour
            # On failure, come back to the frontier and allow at least a straight
            # trip to the goal. This one-step estimate is not an optimality bound.
            cost = p*remaining + (1-p)*(detour+d)
            if any(length(point,past) < 5 for past in self.visited):
                cost += 3.
            if self.choice and length(point,self.choice[0]) < 9:
                cost -= .6
            ranked.append((cost+length(here,point)*CELL,point,layers,p,remaining,detour))
        return sorted(ranked)

    def route(self, here, target):
        safe = UnknownOrBlocked(self.safe)
        if target in self.safe:
            path = yield from plan(here,target,safe,SEARCH_BATCH)
            if path:
                self.choice = None
                self.count = 0
                return path
        ranked = self.rank(here,target)
        self.count = len(ranked)
        best, selected, route = float("inf"), None, []
        for i,(bound,point,layers,p,remaining,detour) in enumerate(ranked):
            if bound >= best:
                break
            # Allow at most one non-trivial search per worker call. Subsequent
            # clear segments only need a ray test and can share the same tick.
            if i and not clear(here,point,safe):
                yield
            path = yield from plan(here,point,safe,SEARCH_BATCH)
            if not path:
                continue
            actual = sum(length(a,b) for a,b in zip([here]+path,path))
            score = bound + CELL*(actual-length(here,point))
            if score < best:
                best, route = score, path
                selected = point, layers, p, remaining, detour
        self.choice = selected
        return route


def make_explorer():
    return Explorer(globals().get("GEOMETRIC_ONLY",False))


explorer = make_explorer()
STOP = Guidance(*(0.,)*10)


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan,
            attitude: BodyQuaternion, yaw_bias: Angle, *, dt: float) -> Guidance:
    global explorer, kinetica_frame
    kinetica_frame = None
    if not 0 < dt <= .1 or not all(map(isfinite,(pos_x,pos_z,*goal,*attitude,yaw_bias))):
        explorer = make_explorer()
        return STOP
    if explorer.last_pose is not None:
        x,z,bias = explorer.last_pose
        if hypot(x-pos_x,z-pos_z) > .20 or abs(yaw_bias-bias) > .15:
            explorer = make_explorer()
    explorer.last_pose = pos_x,pos_z,yaw_bias
    if explorer.target != cell(goal[0],goal[2]):
        explorer.choice = None
        explorer.visited.clear()
    w,x,y,z = attitude
    c,s = cos(yaw_bias*.5),sin(yaw_bias*.5)
    corrected = (c*w+s*y,c*x-s*z,c*y-s*w,c*z+s*x)
    explorer.step((pos_x,0.,pos_z),goal,scan,corrected,dt)
    if not explorer.waypoint:
        return STOP
    error, distance, final = explorer.waypoint
    px,pz = goal[0],goal[2]
    p = remaining = detour = 0.
    if explorer.choice and explorer.path:
        (i,j), layers, p, remaining, detour = explorer.choice
        px,pz = i*CELL,j*CELL
        if layers:
            kinetica_frame = dict(layers=layers,inputs=PASSAGES["INPUTS"],
                outputs=["Шанс пройти","Путь / 10 м","Крюк / 10 м"],
                label=f"Проходов {explorer.count} · X {px:.1f} Z {pz:.1f} · {p:.0%} · путь {remaining:.1f} м · крюк {detour:.1f} м")
    return Guidance(error,distance,float(final),1.,px,pz,p,remaining,detour,float(explorer.count))
