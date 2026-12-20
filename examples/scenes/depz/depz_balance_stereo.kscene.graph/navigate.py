"""Search a corridor from the start heading. Only stereo images, IMU and wheel encoders enter control."""
from collections import deque
from heapq import heappop, heappush
from math import atan2, cos, hypot, pi, sin
from pathlib import Path
import runpy
from typing import NamedTuple

BodyQuaternion = tuple
Angle = float
StereoCamera = dict
CELL = 0.10
CLEARANCE = 0.60  # metres from axle centre, including swept wheels and tracking margin
RADIUS = round(CLEARANCE / CELL)
DISK = [(i, j) for i in range(-RADIUS, RADIUS + 1) for j in range(-RADIUS, RADIUS + 1)
        if i * i + j * j <= RADIUS * RADIUS]
STEPS = [(i, j, hypot(i, j)) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
STOP_M, RESUME_M = 0.020, 0.045


class Output(NamedTuple):
    throttle: float
    turn: float
    visible: float
    range_m: float
    age_s: float


class Command(NamedTuple):
    throttle: float
    turn: float


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def cell(x, z):
    return round(x / CELL), round(z / CELL)


def clear(a, b, blocked):
    # Check both neighbours of a diagonal crossing. Never cut through a blocked corner.
    dx, dz = b[0] - a[0], b[1] - a[1]
    steps = max(1, 2 * max(abs(dx), abs(dz)))
    x, z = a
    for i in range(1, steps + 1):
        nx, nz = a[0] + round(dx * i / steps), a[1] + round(dz * i / steps)
        if (nx, z) in blocked or (x, nz) in blocked or (nx, nz) in blocked:
            return False
        x, z = nx, nz
    return True


def plan(start, goal, blocked):
    """Bound the search and allow unknown cells. New stereo frames can invalidate the route."""
    if start in blocked:
        return []
    if goal in blocked:
        # Prefer a visible stand-off point on our side of the obstacle.
        gx, gz = goal
        candidates = ((gx+i, gz+j) for i in range(-9, 10) for j in range(-9, 10))
        nearby = sorted((p for p in candidates if p not in blocked),
                        key=lambda p: (hypot(p[0]-gx, p[1]-gz),
                                       hypot(p[0]-start[0], p[1]-start[1])))
        if not nearby:
            return []
        for p in nearby:
            if clear(start, p, blocked):
                return [p]
        goal = nearby[0]
    if clear(start, goal, blocked):
        return [goal]
    queue = [(0, 0, start)]
    costs, parent = {start: 0}, {}
    while queue and len(costs) < 3500:
        _, cost, here = heappop(queue)
        if cost > costs[here]:
            continue
        if here == goal:
            path = []
            while here != start:
                path.append(here)
                here = parent[here]
            return path[::-1]
        x, z = here
        for dx, dz, step in STEPS:
            nxt = x + dx, z + dz
            if nxt in blocked or (x + dx, z) in blocked or (x, z + dz) in blocked:
                continue
            total = cost + step
            if total >= costs.get(nxt, 1e9):
                continue
            costs[nxt], parent[nxt] = total, here
            h = hypot(nxt[0] - goal[0], nxt[1] - goal[1])
            heappush(queue, (total + h, total, nxt))
    return []


class Navigator:
    def __init__(self):
        self.target = None
        self.holding = False
        self.x = self.z = self.yaw = 0.
        self.last_angle = self.goal = None
        self.visible = False
        self.candidate = None
        self.sweep = 0.
        self.rest = 0.
        self.seen = -1.
        self.range_m = -1.
        self.latest = -1
        self.age = 1.
        self.elapsed = 0.
        self.history = deque(maxlen=60)
        self.hits = {}
        self.blocked = set()
        self.path = []

    def step(self, camera, attitude, wheel, pitch, dt):
        # Start an arbitrary local frame at the axle. Wheel angles are relative to the chassis.
        w, i, j, k = attitude
        yaw = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
        delta = wrap(yaw-self.yaw)
        mid = self.yaw + .5*delta
        angle = wheel + pitch
        ds = 0. if self.last_angle is None else -.30*(angle-self.last_angle)
        self.x += ds*cos(mid)
        self.z += ds*sin(mid)
        self.last_angle, self.yaw = angle, yaw
        x, z = self.x, self.z
        self.age += dt
        self.history.append((kinetica_time_ns * 1e-9, x, z, attitude))
        fresh = self.update_map(camera)
        # Put the temporary search waypoint beyond the measured obstacle horizon
        # plus the clearance margin, so an approaching wall cannot become the goal.
        gx, gz = self.goal if self.goal is not None else (x + vision["MAX_DEPTH"] + 2*CLEARANCE, 0.)
        self.range_m = hypot(gx-x, gz-z) if self.goal is not None else -1.
        if self.age > .40:
            self.visible = False
            self.candidate = None
            return Command(0., 0.)
        if self.elapsed <= 1.30:
            return Command(0., 0.)
        if self.sweep is not None:
            if self.visible:
                self.sweep = None
                self.rest = 0.
            else:
                self.sweep += delta
                if self.sweep < 2*pi:
                    return Command(0., .40)
                self.sweep = None
                self.rest = 0.
                return Command(0., 0.)
        # The forward camera loses the raised marker before the axle reaches it.
        # Stop within the footprint instead of chasing the last centimetres of dead reckoning.
        if self.goal is not None and (self.range_m <= .16 or
                                      (self.holding and (not self.visible or self.range_m < .26))):
            self.holding = True
            self.rest = 0. if self.visible else self.rest+dt
            if self.rest >= 4.:
                self.sweep = 0.
            return Command(0., 0.)
        self.rest = 0.
        self.holding = False
        return self.drive(x, z, yaw, gx, gz, fresh)

    def drive(self, x, z, yaw, gx, gz, fresh):
        bearing = wrap(atan2(gz-z, gx-x) - yaw)
        face = Command(0., max(-.65, min(.65, 2.0 * bearing)))
        here, target = cell(x, z), cell(gx, gz)
        # A rounded cell can enter the tracking margin at a bend. Choose
        # an outward heading that increases clearance to every close return.
        if here in self.blocked:
            near = [(x-CELL*i, z-CELL*j) for i,j in self.hits
                    if hypot(x-CELL*i, z-CELL*j) <= CLEARANCE+.12]
            for i in range(13):
                for turn in (i, -i):
                    angle = yaw + bearing + turn * pi / 12
                    if all(dx*cos(angle) + dz*sin(angle) > .12 for dx,dz in near):
                        delta = wrap(angle - yaw)
                        return Command(.20 if abs(delta) < .14 else 0.,
                                       max(-.65, min(.65, 2.0 * delta)))
            return Command(0., 0.)
        if target != self.target or fresh:
            self.target = target
            self.path = plan(here, target, self.blocked)
        if not self.path:
            return face
        end = self.path[-1]
        exact = end == target
        if not exact:
            gx, gz = CELL * end[0], CELL * end[1]
        distance = hypot(gx - x, gz - z)
        stop, resume = (STOP_M, RESUME_M) if exact else (.12, .22)
        self.holding = distance <= (resume if self.holding else stop)
        if self.holding:
            return Command(0., 0.) if exact else face
        # Aim at the furthest visible waypoint. Preserve the exact final position.
        for p in reversed(self.path):
            if clear(here, p, self.blocked):
                break
        else:
            return face
        tx, tz = (gx, gz) if p == end else (CELL * p[0], CELL * p[1])
        error = wrap(atan2(tz - z, tx - x) - yaw)
        # Stop smoothly and avoid turning through pi after a small overshoot.
        reverse = p == end and distance < .12 and cos(error) < 0.
        if reverse:
            error = wrap(error + pi)
        # At full throttle the wheels travel 0.96 m/s. Limit approach speed
        # by distance and reserve steering authority on bends.
        drive = min(.55 if p == end else .4, .70 * distance) * max(0., cos(error)) ** 6
        if reverse:
            drive = -drive
        steer = max(-.85, min(.85, 2.8 * error))
        return Command(drive * (1 - .82 * abs(steer)), steer)

    def update_map(self, camera, *, track_marker=True):
        now = self.history[-1][0]
        if "frame" in camera:
            if camera["frame"] is None:
                return False
            disp, fx, baseline = camera["frame"]
            stamp, boxes = now, (None, None)
        else:
            data = stream.read(camera["sensor"])
            if data is None or data[0] != camera["sensor"]:
                return False
            _, stamp, disp, fx, baseline, boxes = data
        if not self.latest < stamp <= now or now - stamp > .40:
            return False
        pose = vision["pose_at"](tuple(self.history), stamp)
        if pose is None:
            return False
        self.latest = stamp
        px, pz, q = pose
        hits = vision["points"](disp, fx, baseline, q, boxes[0])
        if track_marker:
            h, w = disp.shape
            marker = vision["marker"](boxes, fx, baseline, (w-1)*.5, (h-1)*.5, q)
            self.observe_marker(stamp, px, pz, marker)
        if hits is None:
            return False
        self.age = now - stamp
        for dx, dz in hits:
            self.hits[cell(px+dx, pz+dz)] = stamp
        self.hits = {p: t for p, t in self.hits.items() if stamp - t <= 9.}
        self.blocked = {(a+i, b+j) for a, b in self.hits for i, j in DISK}
        return True

    def observe_marker(self, stamp, px, pz, marker):
        self.visible = False
        if marker is None:
            self.candidate = None
        else:
            estimate = px+marker[0], pz+marker[1]
            if self.candidate is not None:
                t, a, b = self.candidate
                self.visible = stamp-t <= .35 and hypot(a-estimate[0], b-estimate[1]) < .55
            self.candidate = stamp, *estimate
        if self.visible:
            if self.goal is None or stamp-self.seen > .5:
                self.goal = estimate
            else:
                self.goal = tuple(.65*a+.35*b for a, b in zip(self.goal, estimate))
            self.seen = stamp


vision = runpy.run_path(str(Path(__file__).with_name("stereo.py")))
stream = vision["Stream"]()
navigator = Navigator()


def compute(camera: StereoCamera, attitude: BodyQuaternion,
            wheel: Angle, pitch: Angle, *, dt: float) -> Output:
    global navigator
    if dt <= 0 or dt > .1:
        navigator = Navigator()
        return Output(0., 0., 0., -1., 1.)
    navigator.elapsed += dt
    command = navigator.step(camera, attitude, wheel, pitch, dt)
    return Output(*command, float(navigator.visible), navigator.range_m, navigator.age)
