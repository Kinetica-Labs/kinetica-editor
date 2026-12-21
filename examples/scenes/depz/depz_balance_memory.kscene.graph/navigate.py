"""Local stereo navigation on a preloaded route, independent of the animated marker."""
from math import atan2, hypot
from pathlib import Path
import runpy
from typing import NamedTuple

import numpy as np

BodyQuaternion = tuple
Angle = float
StereoCamera = dict
KINETICA_PATHS = True
folder = Path(__file__).resolve().parent
base = runpy.run_path(str(folder.parent / "depz_balance_stereo.kscene.graph" / "navigate.py"))
vision = base["vision"]
walls = runpy.run_path(str(folder / "walls.py"))
motion = runpy.run_path(str(folder / "motion.py"))
Route = runpy.run_path(str(folder / "route.py"))["Route"]


class MotionStream(vision["Stream"]):
    def __init__(self):
        super().__init__()
        self.tracker = motion["Tracker"](rear=False)

    def measure(self, stamp, left, right, disparity, fx, baseline):
        return self.tracker.update(stamp, left, disparity, fx, baseline)


stream = MotionStream()


class Output(NamedTuple):
    throttle: float
    turn: float
    map_x: float
    map_z: float
    range_m: float
    walls: float
    matches: float
    front_s: float
    yaw: Angle
    dx_m: float
    dz_m: float
    dyaw: Angle
    inliers: float
    waypoint: float
    lap: float


class Navigator(base["Navigator"]):
    def __init__(self):
        super().__init__()
        self.map = walls["WallMap"]()
        self.last = -1.
        self.good = -1.
        self.pending = {}
        self.route = Route()
        self.delta = (0., 0., 0.)
        self.tracked = 0
        self.visual_stamp = -1.

    def correct(self, change, stamp, pose):
        if change is None:
            return
        old = vision["pose_at"](tuple(self.history), change.start)
        if old is None:
            return
        result = motion["innovation"](change, old, pose, np.asarray(vision["rotation"](old[2])),
                                      np.asarray(vision["rotation"](pose[2])))
        if result is None:
            return
        error, delta = result
        self.map.correct_motion(pose[0], pose[1], *error)
        if stamp >= self.visual_stamp:
            self.visual_stamp = stamp
            self.delta, self.tracked = delta, change.inliers

    def observe(self, camera, now):
        if "frame" in camera:
            if camera["frame"] is None:
                return False
            stamp = now
            disp, fx, baseline = camera["frame"]
            change = camera.get("motion")
        else:
            data = stream.read(camera["sensor"])
            if data is None or data[0] != camera["sensor"]:
                return False
            _, stamp, disp, fx, baseline, change = data
        if not self.last < stamp <= now or now-stamp > .40:
            return False
        pose = vision["pose_at"](tuple(self.history), stamp)
        if pose is None:
            return False
        self.last = stamp
        x, z, attitude = pose
        w, i, j, k = attitude
        points = vision["points"](disp,fx,baseline,attitude)
        if points is None:
            return False
        self.good = stamp
        self.correct(change, stamp, pose)
        self.map.observe(points,x,z,atan2(2*(i*k-w*j),1-2*(j*j+k*k)))
        # Distinct frames must support a new obstacle cell. Keep confirmed surfaces
        # outside the field of view, but retire old observations on a bounded clock.
        cells = {base["cell"](*self.map.pose(x+dx,z+dz)) for dx,dz in points}
        for cell in cells:
            previous = self.pending.get(cell, -1.)
            if cell in self.hits or 0. < abs(stamp-previous) < .45:
                self.hits[cell] = max(previous, stamp)
            self.pending[cell] = max(previous, stamp)
        return True

    def step(self, front, attitude, odom_x, odom_z, dt, now):
        global kinetica_paths
        self.elapsed += dt
        self.history.append((now,odom_x,odom_z,attitude))
        fresh = self.observe(front,now)
        if fresh:
            self.pending = {p:t for p,t in self.pending.items() if now-t <= .45}
            self.hits = {p:t for p,t in self.hits.items() if now-t <= 45.}
            self.blocked = {(a+i,b+j) for a,b in self.hits for i,j in base["DISK"]}
        x, z = self.map.pose(odom_x,odom_z)
        w, i, j, k = attitude
        yaw = atan2(2*(i*k-w*j),1-2*(j*j+k*k)) + self.map.angle
        age = now - self.good
        drive = turn = 0.
        distance = -1.
        if self.elapsed < 1.30 or age > .40:
            self.path = []
            self.target = None
        else:
            gx, gz = self.route.target(x, z, lambda u, v: base["cell"](u, v) in self.blocked)
            distance = hypot(gx-x,gz-z)
            drive, turn = self.drive(x,z,yaw,gx,gz,fresh)
            # The shared planner can request a small reverse after overshoot.
            # Only forward travel is observed. The balance controller stays bidirectional.
            drive = max(0., drive)
        # The axle moves between exposures. Update its short plan on every control tick.
        path = self.path
        stride = max(1, (len(path)+21)//22)
        selected = [(x,z)] + [(a*base["CELL"], b*base["CELL"]) for a,b in path[:-1:stride]]
        if path:
            end = (gx, gz) if path[-1] == self.target else (path[-1][0]*base["CELL"],path[-1][1]*base["CELL"])
            selected.append(end)
        kinetica_paths = {"moving": self.route.lines, "selected": [selected] if path else []}
        if now-self.visual_stamp > .25:
            self.delta, self.tracked = (0., 0., 0.), 0
        return Output(drive, turn, x, z, distance, float(len(self.map.anchors)), float(self.map.matches),
                      age, yaw, *self.delta, float(self.tracked),
                      float(self.route.index+1), float(self.route.lap))


navigator = Navigator()


def compute(front: StereoCamera, attitude: BodyQuaternion,
            odom_x: float, odom_z: float, *, dt: float) -> Output:
    global navigator, kinetica_paths
    if dt <= 0. or dt > .1:
        navigator = Navigator()
        kinetica_paths = None
        return Output(0.,0.,0.,0.,-1.,0.,0.,1.,0.,0.,0.,0.,0.,1.,0.)
    return navigator.step(front,attitude,odom_x,odom_z,dt,kinetica_time_ns*1e-9)
