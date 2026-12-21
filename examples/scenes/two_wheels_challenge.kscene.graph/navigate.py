"""Local navigation from one GNSS fix, IMU heading and floor-filtered lidar."""
from collections import deque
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
LIMIT = round(19.0 / CELL)  # cells, one metre of braking room inside the 40 m floor
BATCH = 1200  # maximum heap pops per simulation step
MAX_CELLS = 16000


def inside(p):
    return max(abs(p[0]), abs(p[1])) <= LIMIT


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


def plan(start, goal, blocked, batch=BATCH, preferred_clearance=None):
    """Bound each search slice. Membership in blocked defines traversable space."""
    if not inside(start) or not inside(goal) or start in blocked:
        return []
    if goal in blocked:
        # Prefer a visible stand-off point on our side of the obstacle.
        gx, gz = goal
        candidates = ((gx+i, gz+j) for i in range(-9, 10) for j in range(-9, 10))
        nearby = sorted((p for p in candidates if inside(p) and p not in blocked),
                        key=lambda p: (hypot(p[0]-gx, p[1]-gz),
                                       hypot(p[0]-start[0], p[1]-start[1])))
        if not nearby:
            return []
        for i, p in enumerate(nearby):
            if i and i % 16 == 0:
                yield
            if clear(start, p, blocked):
                return [p]
        goal = nearby[0]
    if clear(start, goal, blocked) and (preferred_clearance is None or
            (start not in preferred_clearance and clear(start, goal, preferred_clearance))):
        return [goal]
    queue = [(0, 0, start)]
    costs, parent = {start: 0}, {}
    pops = 0
    while queue and len(costs) < MAX_CELLS:
        if pops == batch:
            yield
            pops = 0
        pops += 1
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
            if not inside(nxt) or nxt in blocked or (x + dx, z) in blocked or (x, z + dz) in blocked:
                continue
            # A cell in the comfort margin is traversable at a higher cost.
            # The collision footprint remains a hard constraint.
            penalty = 1. if preferred_clearance is not None and nxt in preferred_clearance else 0.
            total = cost + step * (1. + penalty)
            if total >= costs.get(nxt, 1e9):
                continue
            costs[nxt], parent[nxt] = total, here
            h = hypot(nxt[0] - goal[0], nxt[1] - goal[1])
            heappush(queue, (total + h, total, nxt))
    return []


class WallMemory:
    """Sparse 10 cm grid. A vote counts once per scan, never once per beam."""
    def __init__(self):
        self.score = {}
        self.confirmed = set()
        self.visible_free = set()

    def observe(self, origin, returns):
        ox, oz = origin
        free = set()
        # Only valid, floor-filtered returns prove a clear line of sight. Leave
        # two cells before the hit for pose error and range noise. No evidence
        # behind a hit, in missing beams or beyond the reliable mapping radius.
        for x, z in returns:
            dx, dz = x-ox, z-oz
            steps = max(abs(dx), abs(dz))
            if steps <= 2:
                continue
            sx, sz = dx/steps, dz/steps
            for k in range(1, min(steps-2, 51)):
                free.add((ox+round(k*sx), oz+round(k*sz)))
        # The legacy ray walk limits the largest coordinate, so diagonals may
        # extend farther. Only promote cells within a metric radius to known free.
        self.visible_free = {(x, z) for x, z in free - returns
                             if (x-ox)**2 + (z-oz)**2 <= (5./CELL)**2}
        removed = []
        for hit in free.intersection(self.score) - returns:
            self.score[hit] -= 1
            if self.score[hit] <= 0:
                self.forget(hit)
                removed.append(hit)
        for hit in returns:
            if not inside(hit) or hypot(hit[0]-ox, hit[1]-oz)*CELL > 5.:
                continue
            score = self.score[hit] = min(5, self.score.get(hit, 0)+1)
            if score >= 3:
                self.confirmed.add(hit)
        return removed

    def forget(self, hit):
        self.score.pop(hit, None)
        self.confirmed.discard(hit)


class Navigator:
    def __init__(self, clearance=CLEARANCE, history_s=30, remember=False, preferred_clearance=None):
        if not CELL <= clearance <= CLEARANCE or not 0 < history_s <= 30:
            raise ValueError("Invalid clearance or scan history")
        self.history_ns = int(history_s*1e9)
        self.clearance = clearance
        if preferred_clearance is not None and not clearance <= preferred_clearance <= CLEARANCE:
            raise ValueError("Invalid preferred clearance")
        self.disk = [(i,j) for i,j in DISK if i*i+j*j <= (clearance/CELL)**2 + 1e-9]
        self.margin = [(i,j) for i,j in DISK if preferred_clearance is not None and
                       i*i+j*j <= (preferred_clearance/CELL)**2 + 1e-9 and (i,j) not in self.disk]
        self.target = None
        self.holding = False
        self.anchor = None
        self.offset = 0.0
        self.remember = remember
        self.latest = -1
        self.age = 0
        self.reset_map()

    def reset_map(self):
        self.memory = WallMemory() if self.remember else None
        self.hits = {}
        self.scans = deque()
        self.blocked = {}
        self.caution = {}
        self.narrow = False
        self.path = []
        self.search = None
        self.retry = 0.
        self.forward = 0.
        self.previous_drive = 0.
        self.previous_fix = None
        self.vx = self.vz = 0.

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
        returns = set()
        ranges = scan["ranges"]
        for i, r in enumerate(ranges):
            if not 0.15 <= r < 12:
                continue
            angle = 2 * pi * i / len(ranges) - pi
            forward = r * cos(angle) * pitch_cos - 0.105 * pitch_cos - 0.595 * pitch_sin
            right = -r * sin(angle)
            hit = cell(x + c * forward - s * right, z + s * forward + c * right)
            returns.add(hit)
        if self.memory is not None:
            offset = -.105*pitch_cos - .595*pitch_sin
            origin = cell(x+c*offset, z+s*offset)
            for hit in self.memory.observe(origin, returns):
                del self.hits[hit]
                self.inflate(hit, -1)
        # Inflate only changed cells. Overlapping clearance disks need reference counts.
        for hit in returns:
            if hit not in self.hits:
                self.inflate(hit, 1)
            self.hits[hit] = stamp
        self.scans.append((stamp, returns))
        while stamp - self.scans[0][0] > self.history_ns:
            old, points = self.scans.popleft()
            for hit in points:
                if self.hits.get(hit) == old:
                    if self.memory is not None:
                        if hit in self.memory.confirmed:
                            continue
                        self.memory.forget(hit)
                    del self.hits[hit]
                    self.inflate(hit, -1)
        return True

    def inflate(self, hit, delta):
        self._inflate(hit, delta, self.disk, self.blocked)
        if self.margin:
            self._inflate(hit, delta, self.margin, self.caution)

    @staticmethod
    def _inflate(hit, delta, disk, counts):
        x, z = hit
        for i, j in disk:
            p = x + i, z + j
            count = counts.get(p, 0) + delta
            if count:
                counts[p] = count
            else:
                del counts[p]

    def route(self, here, target):
        if not self.margin:
            return (yield from plan(here, target, frozenset(self.blocked)))
        # Straight, unobstructed requests must still respond immediately.
        if self.blocked and not clear(here, target, self.blocked):
            yield
        return (yield from plan(here, target, frozenset(self.blocked), batch=320,
                                preferred_clearance=frozenset(self.caution)))

    def can_drive(self, here, point):
        if not clear(here, point, self.blocked):
            return False
        if self.margin:
            # Shortcut only through the same margin the search had to use.
            tight = here in self.caution or not clear(here, point, self.caution)
            if tight and not self.narrow:
                return False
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
            self.forward = 0.
        elif hypot(x-ax, z-az) >= .20:
            course = atan2(z-az, x-ax)
            error = wrap(course - (previous + .5 * delta) - self.offset)
            if abs(error) < .45:
                self.offset = wrap(self.offset + .35 * error)
            elif self.forward >= .65:
                # After a long standstill the gyro may be more than 26 degrees off.
                # Reacquire only on sustained forward travel, never while backing up.
                self.offset = wrap(self.offset + error)
                self.reset_map()
                self.age = 1.  # wait for a new scan in the corrected frame
            self.anchor = x, z, yaw
        return wrap(yaw + self.offset)

    def step(self, fix, goal, scan, attitude, dt):
        self.aim = None
        self.narrow = False
        self.waypoint = None
        x, _, z = fix
        here, target = cell(x, z), cell(goal[0], goal[2])
        if not inside(here):
            # Keep an out-of-course fix out of the velocity, course and lidar history.
            self.reset_map()
            self.anchor = self.target = None
            self.age = 1.
            return Command(0., 0.)
        if self.memory is None and self.latest >= 0 and scan["sample_ns"] - self.latest > 1_000_000_000:
            self.reset_map()
        # Filter the derivative of the measured position, not target jumps.
        if self.previous_fix is not None:
            px, pz = self.previous_fix
            alpha = dt / (.18 + dt)
            self.vx += alpha * ((x - px) / dt - self.vx)
            self.vz += alpha * ((z - pz) / dt - self.vz)
        self.previous_fix = x, z
        self.forward = self.forward + dt if self.previous_drive > .12 else 0.
        self.previous_drive = 0.
        yaw = self.heading(x, z, attitude)
        self.age += dt
        fresh = self.update_map(scan, x, z, yaw, attitude)
        if self.latest < 0 or self.age > .55:
            self.search = self.target = None
            self.path = []
            return Command(0., 0.)
        bearing = wrap(atan2(goal[2] - z, goal[0] - x) - yaw)
        face = Command(0., max(-.65, min(.65, 2.0 * bearing)))
        self.retry = max(0., self.retry - dt)
        if target != self.target:
            self.target = target
            self.search = None
            self.path = []
            self.retry = 0.
            self.holding = False
        if not inside(target):
            return Command(0., 0.)
        # A rounded cell can enter the tracking margin at a bend. Choose
        # an outward heading that increases clearance to every close return.
        if here in self.blocked:
            self.narrow = True
            self.search = None
            self.path = []
            near = [(x-CELL*i, z-CELL*j) for i,j in self.hits
                    if hypot(x-CELL*i, z-CELL*j) <= self.clearance+.12]
            for i in range(13):
                for turn in (i, -i):
                    angle = yaw + bearing + turn * pi / 12
                    if all(dx*cos(angle) + dz*sin(angle) > .12 for dx,dz in near):
                        delta = wrap(angle - yaw)
                        self.waypoint = (delta, .18, True)
                        return Command(.20 if abs(delta) < .14 else 0.,
                                       max(-.65, min(.65, 2.0 * delta)))
            return Command(0., 0.)
        # Continue a bounded A* search instead of monopolising the Python worker.
        if self.search is None and self.retry == 0. and (fresh or not self.path):
            self.search = self.route(here, target)
        if self.search is not None:
            try:
                next(self.search)
            except StopIteration as done:
                self.path = done.value
                self.search = None
                if not self.path:
                    self.retry = .5
        if not self.path:
            return Command(0., 0.)
        end = self.path[-1]
        exact = end == target
        gx, gz = (goal[0], goal[2]) if exact else (CELL * end[0], CELL * end[1])
        distance = hypot(gx - x, gz - z)
        stop, resume = (STOP_M, RESUME_M) if exact else (.12, .22)
        self.holding = distance <= (resume if self.holding else stop)
        if self.holding:
            if not exact:
                self.waypoint = (bearing, 0., True)
            return Command(0., 0.) if exact else face
        # Check each steering segment against the latest map, even during a replan.
        # A direct line costs one check. Otherwise limit lookahead to the lidar range.
        if self.margin:
            # Match the line-of-sight test: a diagonal can touch the comfort
            # margin via either neighbouring cell even if both endpoints are clear.
            self.narrow = here in self.caution or any(
                not clear(a, b, self.caution)
                for a, b in zip([here] + self.path[:8], self.path[:9]))
        # Reuse a ray only while its endpoints, path and occupancy stay fixed.
        ray_key = (self.latest, here, self.narrow)
        cached = getattr(self, "_ray", None)
        if cached and cached[0] == ray_key and cached[1] is self.path:
            points = [cached[2]]
        else:
            points = [end, *reversed(self.path[:120])]
        for p in points:
            if self.can_drive(here, p):
                self._ray = ray_key, self.path, p
                break
        else:
            self.path = []
            return Command(0., 0.)
        tx, tz = (gx, gz) if p == end else (CELL * p[0], CELL * p[1])
        error = wrap(atan2(tz - z, tx - x) - yaw)
        # Stop smoothly and avoid turning through pi after a small overshoot.
        reverse = p == end and distance < .30 and cos(error) < 0.
        if reverse:
            error = wrap(error + pi)
        self.waypoint = (error, -distance if reverse else distance, p == end)
        # At full throttle the wheels travel 0.96 m/s. Limit approach speed
        # by distance and reserve steering authority on bends.
        speed = 1.2 * distance
        if p == end:
            closing = ((gx - x) * self.vx + (gz - z) * self.vz) / distance
            speed = max(0., speed - .60 * closing)
        desired = min(.65 if p == end else .4, speed)
        self.aim = (-desired if reverse else desired, error)
        drive = desired * max(0., cos(error)) ** 6
        if reverse:
            drive = -drive
        steer = max(-.85, min(.85, 2.8 * error))
        self.previous_drive = drive * (1 - .82 * abs(steer))
        return Command(self.previous_drive, steer)


navigator = Navigator()


def compute(fix: Position, goal: Position,
            scan: LidarScan, attitude: BodyQuaternion, *, dt: float) -> Command:
    global navigator
    if dt <= 0 or dt > .1:
        navigator = Navigator()
        return Command(0., 0.)
    return navigator.step(fix, goal, scan, attitude, dt)
