"""Local navigation from two GNSS fixes, gravity-relative tilt and floor-filtered lidar."""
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
STOP_M, RESUME_M = 0.035, 0.055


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
    if goal in blocked or start in blocked:
        return []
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
        # Reconstruct pitch from body up and use the GNSS baseline for absolute yaw.
        qw, qx, qy, qz = attitude
        pitch_sin = max(-1., min(1., 2 * (qx * qy + qw * qz)))
        pitch_cos = (1 - pitch_sin ** 2) ** .5
        c, s = cos(yaw), sin(yaw)
        ranges = scan["ranges"]
        for i, r in enumerate(ranges):
            if not 0.15 <= r < 12:
                continue
            angle = 2 * pi * i / len(ranges) - pi
            forward = r * cos(angle) * pitch_cos - 0.595 * pitch_sin
            right = -r * sin(angle)
            hit = cell(x + c * forward - s * right, z + s * forward + c * right)
            self.hits[hit] = stamp
        self.hits = {p: t for p, t in self.hits.items() if stamp - t <= 2_500_000_000}
        self.blocked = {(a + i, b + j) for a, b in self.hits for i, j in DISK}
        return True

    def step(self, left, right, goal, scan, attitude, dt):
        rx, rz = right[0] - left[0], right[2] - left[2]
        if hypot(rx, rz) < .1:
            return Command(0., 0.)
        yaw = atan2(-rx, rz)
        x, z = (left[0] + right[0]) / 2, (left[2] + right[2]) / 2
        self.age += dt
        fresh = self.update_map(scan, x, z, yaw, attitude)
        distance = hypot(goal[0] - x, goal[2] - z)
        self.holding = distance <= (RESUME_M if self.holding else STOP_M)
        if self.holding or self.age > .55:
            return Command(0., 0.)
        here, target = cell(x, z), cell(goal[0], goal[2])
        if target != self.target or fresh:
            self.target = target
            self.path = plan(here, target, self.blocked)
        if not self.path:
            return Command(0., 0.)
        # Aim at the furthest visible waypoint. Preserve the exact final position.
        for p in reversed(self.path):
            if clear(here, p, self.blocked):
                break
        else:
            return Command(0., 0.)
        tx, tz = (goal[0], goal[2]) if p == target else (CELL * p[0], CELL * p[1])
        error = wrap(atan2(tz - z, tx - x) - yaw)
        drive = min(1.05 if p == target else .82, 1.60 * distance) * max(0., cos(error)) ** 6
        steer = max(-.85, min(.85, 2.8 * error))
        return Command(drive * (1 - .82 * abs(steer)), steer)


navigator = Navigator()


def compute(left_fix: Position, right_fix: Position, goal: Position,
            scan: LidarScan, attitude: BodyQuaternion, *, dt: float) -> Command:
    global navigator
    if dt <= 0 or dt > .1:
        navigator = Navigator()
        return Command(0., 0.)
    return navigator.step(left_fix, right_fix, goal, scan, attitude, dt)
