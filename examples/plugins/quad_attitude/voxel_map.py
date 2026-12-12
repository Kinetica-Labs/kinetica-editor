"""Obstacle avoidance for the drone of plugin.py in three dimensions, as a drone's local planner does it (OctoMap's voxels,
an A* over them): the lidar's echoes become voxels of the world by the frame's own estimate - the Kalman place and the IMU's
attitude, never the true pose; every voxel within the frame's reach of an obstacle is blocked; A* over 26 neighbours finds
a way to the goal past them - round, over, under or through an opening - and a carrot runs along it. While the straight
line to the goal is clear, the goal itself is chased: the plan steps in only when something stands in the way.

The lidar lies flat: turned -90° about its X on the frame, its x forward, y left, z up - the IMU's axes (src/devices/Lidar.cpp:
ray (j, i) at elevation -fov_v/2 + j·step_v, azimuth -fov_h/2 + i·step_h counter-clockwise from above). The navigation of
the car (car_path_follow/navigation.py) is the same idea on a flat floor."""
import heapq
import math

CELL = 0.1      # m, a voxel's edge
HITS = 2        # scans that must see a voxel before it is an obstacle: one noisy echo marks nothing
RADIUS = 0.3    # m: the frame's reach (arm 0.14 m + blade 0.065 m) and a margin - the plan keeps the centre this far off
CAUTION = 0.55  # m: closer than this a voxel costs more, so the plan keeps to the middle of a passage: the frame trails its
MARGIN = 0.15   # carrot by some 0.1-0.2 m, and a way hugging RADIUS let a blade touch a post; a straight line keeps RADIUS + MARGIN
NEAR = 0.35     # m: echoes closer than this are the drone's own blades
GROUND = 0.12   # m above the take-off centre: echoes lower are the ground the drone stands on, not an obstacle
SPEED = 0.5     # m/s of the carrot along the plan
LOOKAHEAD = 0.6  # m: the carrot is never further than this ahead of the frame along the plan
REPLAN_S = 0.5  # s between plans while the way is blocked
EXPANSIONS = 20000  # A*'s budget a plan: a plan takes at most some 0.15 s of the tick
REACH = math.ceil(CAUTION / CELL)
BALL = [(a, b, c, r) for a in range(-REACH, REACH + 1) for b in range(-REACH, REACH + 1) for c in range(-REACH, REACH + 1)
        for r in [math.sqrt(a * a + b * b + c * c) * CELL] if r <= CAUTION]
STEPS = [(a, b, c, math.sqrt(a * a + b * b + c * c)) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if a or b or c]


def rays(spec):
    """The scan's ray directions in the lidar's axes, in the order of its ranges (Lidar::directions)."""
    def angles(n, fov):
        if n <= 1:
            return [0.0]
        step = fov / n if fov >= 360 else fov / (n - 1)
        return [math.radians(-fov / 2 + step * k) for k in range(n)]
    h, v = int(spec["rays_h"]), int(spec["rays_v"])
    out = []
    for el in angles(v, min(float(spec["fov_v_deg"]), 180.0)):
        for az in angles(h, min(float(spec["fov_h_deg"]), 360.0)):
            out.append((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
    return out


def cell(p):
    return round(p[0] / CELL), round(p[1] / CELL), round(p[2] / CELL)


def centre(c):
    return c[0] * CELL, c[1] * CELL, c[2] * CELL


class VoxelMap:
    """The voxels seen as obstacles and the blocked space round them, in the editor's world axes (y up)."""

    def __init__(self):
        self.hits = {}
        self.obstacles = set()
        self.blocked = set()
        self.near = {}  # voxel -> its distance to the nearest obstacle, between RADIUS and CAUTION

    def add_scan(self, ranges, directions, origin, q, ground):
        """One scan from the lidar at `origin` (world, m) turned by `q` (scalar first: the lidar's axes - the IMU's forward,
        left, up - into the level frame's); echoes below `ground` (world y) are the ground. Returns the new obstacles."""
        w, x, y, z = q
        # The rotation matrix's rows, the level frame's forward, left, up as the editor's x, -z, y.
        r0 = (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y))
        r1 = (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x))
        r2 = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
        fresh = set()
        for d, (a, b, c) in zip(ranges, directions):
            if d < NEAR:
                continue
            height = origin[1] + d * (r2[0] * a + r2[1] * b + r2[2] * c)
            if height < ground:
                continue
            fresh.add((round((origin[0] + d * (r0[0] * a + r0[1] * b + r0[2] * c)) / CELL), round(height / CELL),
                       round((origin[2] - d * (r1[0] * a + r1[1] * b + r1[2] * c)) / CELL)))
        new = []
        for v in fresh:
            n = self.hits.get(v, 0) + 1
            self.hits[v] = n
            if n == HITS:
                self.obstacles.add(v)
                for a, b, c, r in BALL:
                    n = (v[0] + a, v[1] + b, v[2] + c)
                    if r <= RADIUS:
                        self.blocked.add(n)
                    elif r < self.near.get(n, CAUTION):
                        self.near[n] = r
                new.append(v)
        return new

    def clear(self, a, b, margin=0.0):
        """No voxel closer than RADIUS + margin to an obstacle on the segment a-b (world, m), the voxel a stands in left
        out: a frame that brushed an obstacle may leave it."""
        length = math.dist(a, b)
        n = max(1, math.ceil(length / (CELL / 2)))
        start = cell(a)
        for k in range(1, n + 1):
            c = cell(tuple(p + (q - p) * k / n for p, q in zip(a, b)))
            if c != start and (c in self.blocked or self.near.get(c, CAUTION) < RADIUS + margin):
                return False
        return True

    def plan(self, start, goal, low):
        """A* over 26 neighbours from `start` to `goal` (world, m), never below `low` (world y): the corners of the way,
        straight lines between them clear; None when there is none within the budget."""
        s, g = cell(start), cell(goal)
        if g in self.blocked:
            return None
        floor = round(low / CELL)
        span = [(min(s[i], g[i]) - 30, max(s[i], g[i]) + 30) for i in range(3)]  # 3 m round the start and the goal

        def h(c):
            return 1.2 * math.sqrt((c[0] - g[0]) ** 2 + (c[1] - g[1]) ** 2 + (c[2] - g[2]) ** 2)  # weighted: fewer cells

        frontier, came, cost = [(h(s), 0.0, s)], {s: None}, {s: 0.0}
        while frontier and len(came) < EXPANSIONS:
            _, spent, c = heapq.heappop(frontier)
            if c == g:
                way = []
                while c is not None:
                    way.append(centre(c))
                    c = came[c]
                way.reverse()
                way[0], way[-1] = tuple(start), tuple(goal)
                return self.straighten(way)
            if spent > cost[c]:
                continue
            for a, b, d, length in STEPS:
                n = (c[0] + a, c[1] + b, c[2] + d)
                if n in self.blocked or n[1] < floor or not all(lo <= n[i] <= hi for i, (lo, hi) in enumerate(span)):
                    continue
                r = self.near.get(n)
                new = spent + length * (1.0 if r is None else 1.0 + 3.0 * (CAUTION - r) / (CAUTION - RADIUS))
                if new < cost.get(n, math.inf):
                    cost[n], came[n] = new, c
                    heapq.heappush(frontier, (new + h(n), new, n))
        return None

    def straighten(self, way):
        """The fewest corners: from each kept point, the furthest point the straight line still reaches clear."""
        out, i = [way[0]], 0
        while i < len(way) - 1:
            j = len(way) - 1
            while j > i + 1 and not self.clear(way[i], way[j], MARGIN):
                j -= 1
            out.append(way[j])
            i = j
        return out


class Navigator:
    """The map, the plan to the goal and the carrot on it, for one frame."""

    def __init__(self, lidar, spec, lever):
        self.lidar, self.lever = lidar, lever  # lever: the lidar from the centre of mass, in the IMU's axes
        self.directions = rays(spec)
        self.map = VoxelMap()
        self.path, self.carrot, self.takeoff = None, None, None
        self.replan_in, self.last_scan = 0.0, -1
        self.state = "Путь свободен"

    def observe(self, reading, position, q):
        """A new scan into the map, placed by the estimate: `position` the centre (world), `q` the IMU's attitude."""
        stamp = reading.get("sample_ns", -1)
        if position is None or not reading.get("ranges") or stamp == self.last_scan:
            return []
        self.last_scan = stamp
        if self.takeoff is None:
            self.takeoff = position[1]
        w, x, y, z = q
        lx, ly, lz = self.lever
        # The lever turned into the level frame (q v q*), then forward, left, up -> the editor's x, y, z.
        t = (2 * (y * lz - z * ly), 2 * (z * lx - x * lz), 2 * (x * ly - y * lx))
        f = (lx + w * t[0] + y * t[2] - z * t[1], ly + w * t[1] + z * t[0] - x * t[2], lz + w * t[2] + x * t[1] - y * t[0])
        origin = (position[0] + f[0], position[1] + f[2], position[2] - f[1])
        return self.map.add_scan(reading["ranges"], self.directions, origin, q, self.takeoff + GROUND)

    def steer(self, position, goal, dt):
        """The point to chase now: the goal while the line to it is clear, else the carrot on the plan round what stands
        between. The second value says which."""
        if self.map.clear(position, goal, MARGIN):
            self.path, self.carrot, self.state = None, None, "Путь свободен"
            return goal, False
        self.replan_in -= dt
        if self.path is None or self.replan_in <= 0 or not all(self.map.clear(a, b) for a, b in zip(self.path[1:], self.path[2:])):
            self.replan_in = REPLAN_S
            low = min(self.takeoff + RADIUS, position[1], goal[1])
            path = self.map.plan(position, goal, low)
            if path:
                self.path, self.state = path, "Облёт по плану"
            elif self.path is None:
                self.state = "Пути нет - держит место"
                return tuple(position) if self.carrot is None else self.carrot, True
        if self.carrot is None:
            self.carrot = tuple(position)
        ahead = self.ahead(position)
        gap = math.dist(ahead, self.carrot)
        if gap > 1e-9:
            self.carrot = tuple(c + (a - c) * min(1.0, SPEED * dt / gap) for c, a in zip(self.carrot, ahead))
        return self.carrot, True

    def ahead(self, position):
        """The point LOOKAHEAD along the plan past its point nearest to the frame."""
        best, at = math.inf, (0, 0.0)
        for k, (a, b) in enumerate(zip(self.path, self.path[1:])):
            ab = [q - p for p, q in zip(a, b)]
            length2 = sum(v * v for v in ab) or 1e-12
            s = max(0.0, min(1.0, sum((p - q) * v for p, q, v in zip(position, a, ab)) / length2))
            d = math.dist(position, [q + s * v for q, v in zip(a, ab)])
            if d < best:
                best, at = d, (k, s * math.sqrt(length2))
        k, along = at
        left = LOOKAHEAD + along
        for a, b in zip(self.path[k:], self.path[k + 1:]):
            length = math.dist(a, b)
            if length >= left:
                return tuple(p + (q - p) * left / length for p, q in zip(a, b))
            left -= length
        return self.path[-1]
