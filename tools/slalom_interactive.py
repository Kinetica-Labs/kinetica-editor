"""Live course node. Use the learned controller with a lidar map for detours."""
import json
from math import atan2, cos, hypot, isfinite, pi, tanh
from pathlib import Path
import runpy
from typing import NamedTuple

Position = BodyQuaternion = tuple
LidarScan = dict
Angle = float
KINETICA_LAYERS = (39, 32, 16, 1)
folder = Path(__file__).resolve().parent
policy = runpy.run_path(str(folder / "policy.py"))
route = runpy.run_path(str(folder / "navigate.py"))


weights = policy["check_network"](json.loads((folder/"network.json").read_bytes()))[1]


class Output(NamedTuple):
    demand: float
    heading: Angle


def preview(obs, choice, bearing, distance, mode):
    # Replay just the selected candidate from the same scan, with the scorer's exact math.
    global kinetica_frame
    sector = round((choice.course-bearing)*policy["N"]/(2*pi)) % policy["N"]
    x = policy["candidates"](policy["ring_of"](obs.hits, bearing), distance)[sector]
    layers = [x]
    for i, (w, b) in enumerate(weights):
        x = [a+sum(v*k for k,v in zip(row,x)) for row,a in zip(w,b)]
        if i < 2:
            x = [tanh(v) for v in x]
        layers.append(x)
    offset = (sector*10+180)%360-180
    kinetica_frame = dict(layers=layers, outputs=["Оценка"],
                          label=f"{mode}   ·   {offset:+d}°   ·   {distance:.2f} м")


class Controller:
    def __init__(self):
        self.pilot = policy["Pilot"]()
        self.navigator = route["Navigator"]()
        self.detour = False
        self.target = None
        self.best = float("inf")
        self.stalled = 0.
        self.last = None
        self.probing = True

    def step(self, x, z, goal, scan, attitude, speed, dt):
        global kinetica_frame
        old_stamp = self.pilot.observer.stamp
        self.pilot.step(x, z, goal, scan, attitude, speed, dt)
        obs = self.pilot.observer
        choice = self.pilot.policy
        if not choice and self.last:
            kinetica_frame = None
            self.last = False
        dx, dz = goal[0]-x, goal[2]-z
        distance = hypot(dx, dz)
        if obs.age > .55 or max(abs(x), abs(z), abs(goal[0]), abs(goal[2])) > 19.:
            self.detour = False
            self.target = None
            return Output(0., 0.)

        # Let the learned policy traverse ordinary gates. Detect loops by progress
        # towards a fixed target, not by wheel speed (a spinning robot can be fast).
        if self.target is None or hypot(goal[0]-self.target[0], goal[2]-self.target[1]) > .15:
            self.target = goal[0], goal[2]
            self.detour = False
            self.probing = True
            self.best, self.stalled = distance, 0.
        if distance < .65 or distance < self.best - .15:
            self.best, self.stalled = distance, 0.
            self.probing = False
        else:
            self.stalled += dt
        nav = self.navigator
        planned = nav.step((x, 0., z), goal, scan, attitude, dt)
        # A long barrier needs a committed turn even before a loop is observed.
        # Count path length in metres, including diagonal grid steps.
        if self.probing and len(nav.path) > 1 and obs.stamp != old_stamp:
            here = route["cell"](x, z)
            length = route["CELL"] * sum(hypot(a-c, b-d) for (a,b),(c,d)
                                         in zip([here]+nav.path, nav.path))
            if length > 1.23 * distance + .20:
                self.detour = True
        if self.stalled > 5.:
            self.detour = True
        if self.detour:
            # Keep the passage even when the shortest way around starts away from
            # the cube. Return to precision approach only on a clear final segment.
            if distance < .8 and nav.path == [nav.target]:
                self.detour = False
                self.best, self.stalled = distance, 0.
        if choice and (obs.stamp != old_stamp or not self.last):
            preview(obs, choice, atan2(dz,dx), distance, "Объезд A*" if self.detour else "Курс")
        self.last = bool(choice)
        if self.detour:
            if nav.aim is not None:
                drive, angle = nav.aim
                return Output(max(-1.,min(1.,drive/.46)),angle)
            # The inflated margin has a separate, low-speed escape manoeuvre.
            return Output(planned.throttle/.46, planned.turn/2.)
        if choice:
            return Output(1., policy["wrap"](choice.course-obs.yaw))
        if self.pilot.holding or distance == 0.:
            return Output(0., 0.)
        # Final approach. Only the short reverse manoeuvre requests negative travel.
        error = policy["wrap"](atan2(dz,dx)-obs.yaw)
        reverse = distance < .30 and cos(error) < 0.
        closing = (dx*self.pilot.vx+dz*self.pilot.vz)/distance
        effort = min(1., max(0., (1.2*distance-.60*closing)/.46))
        return Output(-effort, policy["wrap"](error+pi)) if reverse else Output(effort,error)


controller = Controller()


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan,
            attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Output:
    global controller, kinetica_frame
    if not 0 < dt <= .1 or not all(map(isfinite, (pos_x, pos_z, *goal, *attitude, speed_mps))):
        controller = Controller()
        kinetica_frame = None
        return Output(0., 0.)
    return controller.step(pos_x, pos_z, goal, scan, attitude, speed_mps, dt)
