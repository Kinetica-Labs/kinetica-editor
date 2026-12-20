"""Drive to an operator waypoint. Only the GNSS measures our position."""
from math import atan2, cos, hypot, sin
from pathlib import Path
import runpy
from typing import NamedTuple

Position = BodyQuaternion = tuple
StereoCamera = dict

# Use the same stereo projection, local map and planner as the visual-only experiment.
shared = Path(__file__).resolve().parents[1] / "depz_balance_stereo.kscene.graph"
stereo = runpy.run_path(str(shared / "navigate.py"))
wrap = stereo["wrap"]


class Output(NamedTuple):
    throttle: float
    turn: float
    range_m: float
    age_s: float


class Navigator(stereo["Navigator"]):
    def __init__(self):
        super().__init__()
        self.anchor = None
        self.offset = 0.
        self.arrived = False

    def heading(self, x, z, attitude):
        # Correct gyro drift only on straight forward segments. A single
        # stationary antenna cannot measure heading. The scene starts facing +X.
        w, i, j, k = attitude
        yaw = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
        if self.anchor is None:
            self.anchor = x, z, yaw
        ax, az, previous = self.anchor
        delta = wrap(yaw - previous)
        if abs(delta) > .16:
            self.anchor = x, z, yaw
        elif hypot(x-ax, z-az) >= .20:
            error = wrap(atan2(z-az, x-ax) - previous - .5*delta - self.offset)
            if abs(error) < .45:
                self.offset = wrap(self.offset + .35*error)
            self.anchor = x, z, yaw
        # Apply the same world-Y rotation to the stereo pose and the steering.
        c, s = cos(.5*self.offset), sin(.5*self.offset)
        q = (c*w+s*j, c*i-s*k, c*j-s*w, c*k+s*i)
        return wrap(yaw+self.offset), q

    def step(self, fix, goal, camera, attitude, dt, now):
        x, _, z = fix
        gx, _, gz = goal
        yaw, q = self.heading(x, z, attitude)
        self.history.append((now, x, z, q))
        self.elapsed += dt
        self.age += dt
        fresh = self.update_map(camera, track_marker=False)
        distance = hypot(gx-x, gz-z)
        # Steering around an almost zero bearing error can send a balancing
        # robot around the waypoint. Latch on distance, even if depth is lost.
        self.arrived = distance <= (.13 if self.arrived else .055)
        if self.arrived:
            return Output(0., 0., distance, self.age)
        if self.elapsed <= 1.30 or self.age > .40:
            return Output(0., 0., distance, self.age)
        command = self.drive(x, z, yaw, gx, gz, fresh)
        return Output(*command, distance, self.age)


navigator = Navigator()


def compute(fix: Position, goal: Position, camera: StereoCamera,
            attitude: BodyQuaternion, *, dt: float) -> Output:
    global navigator
    if dt <= 0 or dt > .1:
        navigator = Navigator()
        return Output(0., 0., -1., 1.)
    return navigator.step(fix, goal, camera, attitude, dt, kinetica_time_ns * 1e-9)
