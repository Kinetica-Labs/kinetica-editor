"""Local navigation from one GNSS fix, IMU heading and floor-filtered lidar."""
from heapq import heappop, heappush
from math import atan2, cos, hypot, pi, sin
from typing import NamedTuple

Position = BodyQuaternion = tuple
LidarScan = dict
CELL = 0.10
CLEARANCE = 0.60  # metres from axle centre, including swept wheels and tracking margin
RADIUS = round(CLEARANCE / CELL)
DISK = [(i, j) for i in range(-RADIUS, RADIUS + 1) for j in range(-RADIUS, RADIUS + 1)
        if i * i + j * j <= RADIUS * RADIUS]
STEPS = [(i, j, hypot(i, j)) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
STOP_M, RESUME_M = 0.020, 0.045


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
    """Bound the search and allow unknown cells. New lidar returns can invalidate the route."""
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
    while queue and len(costs) < 16000:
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
        self.anchor = None
        self.offset = 0.0
        self.latest = -1
        self.age = 0
        self.hits = {}
        self.blocked = set()
        self.path = []

    def update_map(self, scan, x, z, yaw, attitude):
        stamp = scan["sample_ns"]
        if stamp <= self.latest:
            return False
        self.latest, self.age = stamp, 0
        # This scene's single 360-degree ring is mounted at -90 degrees about X.
        # Reconstruct pitch from body up and use the corrected IMU heading.
        qw, qx, qy, qz = attitude
        pitch_sin = max(-1., min(1., 2 * (qx * qy + qw * qz)))
        pitch_cos = (1 - pitch_sin ** 2) ** .5
        c, s = cos(yaw), sin(yaw)
        ranges = scan["ranges"]
        for i, r in enumerate(ranges):
            if not 0.15 <= r < 12:
                continue
            angle = 2 * pi * i / len(ranges) - pi
            forward = r * cos(angle) * pitch_cos - 0.105 * pitch_cos - 0.595 * pitch_sin
            right = -r * sin(angle)
            hit = cell(x + c * forward - s * right, z + s * forward + c * right)
            self.hits[hit] = stamp
        self.hits = {p: t for p, t in self.hits.items() if stamp - t <= 30_000_000_000}
        self.blocked = {(a + i, b + j) for a, b in self.hits for i, j in DISK}
        return True

    def heading(self, x, z, attitude):
        # Horizontal projection of the IMU-estimated body +X axis. Start along world +X.
        w, i, j, k = attitude
        yaw = atan2(2 * (i*k - w*j), 1 - 2 * (j*j + k*k))
        if self.anchor is None:
            self.anchor = x, z, yaw
        ax, az, previous = self.anchor
        delta = wrap(yaw - previous)
        # Correct drift on forward, nearly straight segments. Reject turns,
        # short balancing motions and reversals, where course is not heading.
        if abs(delta) > .16:
            self.anchor = x, z, yaw
        elif hypot(x-ax, z-az) >= .60:
            course = atan2(z-az, x-ax)
            error = wrap(course - (previous + .5 * delta) - self.offset)
            if abs(error) < .45:
                self.offset = wrap(self.offset + .35 * error)
            self.anchor = x, z, yaw
        return wrap(yaw + self.offset)

    def step(self, fix, goal, scan, attitude, dt):
        x, _, z = fix
        yaw = self.heading(x, z, attitude)
        self.age += dt
        fresh = self.update_map(scan, x, z, yaw, attitude)
        if self.age > .55:
            return Command(0., 0.)
        bearing = wrap(atan2(goal[2] - z, goal[0] - x) - yaw)
        face = Command(0., max(-.65, min(.65, 2.0 * bearing)))
        here, target = cell(x, z), cell(goal[0], goal[2])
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
        gx, gz = (goal[0], goal[2]) if exact else (CELL * end[0], CELL * end[1])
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
        drive = min(.65 if p == end else .4, 1.2 * distance) * max(0., cos(error)) ** 6
        if reverse:
            drive = -drive
        steer = max(-.85, min(.85, 2.8 * error))
        return Command(drive * (1 - .82 * abs(steer)), steer)


navigator = Navigator()


def compute(fix: Position, goal: Position,
            scan: LidarScan, attitude: BodyQuaternion, *, dt: float) -> Command:
    global navigator
    if dt <= 0 or dt > .1:
        navigator = Navigator()
        return Command(0., 0.)
    return navigator.step(fix, goal, scan, attitude, dt)
