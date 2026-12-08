"""Navigation for the car of plugin.py, in the words of ROS's Nav2: a costmap from the lidar's scans, a global plan by A*
and a carrot that runs along the plan for the car's own follower (Car.step) to chase. Everything is in the car's odometry
frame (x forward at the start, z right, metres), so it needs no true pose: the map drifts with the odometry, as a
robot's local costmap does.

The lidar is a 2-D ring lying flat: turned -90° about its X on the chassis, its z up, its x forward, its y to the left
(src/devices/Lidar.cpp; ray i at -fov/2 + i·fov/n, counter-clockwise from above, as LaserScan has it)."""
import heapq
import math

CELL = 0.1          # m, the costmap's cell
HITS = 2            # scans that must see a cell before it is an obstacle: one noisy ray marks nothing
INFLATE = 0.55      # m: the Husky's half-width 0.47 and a margin - the plan keeps its centre this far from a wall
CAUTION = 0.9       # m: closer than this to a wall a cell costs more, so the plan keeps to the middle of a passage
SPEED = 0.35        # m/s of the carrot along the plan
LOOKAHEAD = 0.7     # m: the carrot is never further than this ahead of the car along the plan
REPLAN_S = 1.0      # s between plans


class Costmap:
    """Cells of the odometry frame seen as obstacles, and how far each free cell is from the nearest one."""

    def __init__(self):
        self.hits = {}         # (i, k) -> scans that hit it
        self.blocked = set()   # cells within INFLATE of an obstacle
        self.near = {}         # cell -> extra cost, within CAUTION of an obstacle

    @staticmethod
    def cell(x, z):
        return round(x / CELL), round(z / CELL)

    def add_scan(self, ranges, fov, origin, heading, footprint):
        """One ring from the lidar at `origin` (x, z) on a car heading `heading` (rad, x towards -z counter-clockwise)."""
        n = len(ranges)
        step = fov / n if fov >= 2 * math.pi - 1e-9 else fov / max(n - 1, 1)
        fresh = set()
        for i, d in enumerate(ranges):
            if d < 0:
                continue
            a = heading - fov / 2 + i * step          # the ray in the odometry frame, counter-clockwise from x
            x, z = origin[0] + d * math.cos(a), origin[1] - d * math.sin(a)
            if footprint(x, z):
                continue                               # the car's own body
            fresh.add(self.cell(x, z))
        for c in fresh:
            self.hits[c] = self.hits.get(c, 0) + 1
            if self.hits[c] == HITS:
                self._inflate(c)

    def _inflate(self, obstacle):
        reach = math.ceil(CAUTION / CELL)
        for di in range(-reach, reach + 1):
            for dk in range(-reach, reach + 1):
                r = math.hypot(di, dk) * CELL
                c = (obstacle[0] + di, obstacle[1] + dk)
                if r <= INFLATE:
                    self.blocked.add(c)
                elif r <= CAUTION:
                    self.near[c] = max(self.near.get(c, 0.0), 4.0 * (CAUTION - r) / (CAUTION - INFLATE))

    def obstacles(self):
        return [c for c, n in self.hits.items() if n >= HITS]


def plan(costmap, start, goal, limit=40000):
    """A* over 8-connected cells from `start` to `goal` (x, z); the points of the path, or None when there is none.
    A start inside the inflation (the car brushed a wall) is allowed: the path leaves it by the cheapest way."""
    s, g = costmap.cell(*start), costmap.cell(*goal)
    if g in costmap.blocked:
        return None
    frontier = [(0.0, 0.0, s)]
    came, cost = {s: None}, {s: 0.0}
    while frontier and len(came) < limit:
        _, spent, c = heapq.heappop(frontier)
        if c == g:
            path = []
            while c is not None:
                path.append((c[0] * CELL, c[1] * CELL))
                c = came[c]
            path.reverse()
            path[-1] = goal
            return path
        if spent > cost[c]:
            continue
        for di in (-1, 0, 1):
            for dk in (-1, 0, 1):
                n = (c[0] + di, c[1] + dk)
                if (di, dk) == (0, 0) or n in costmap.blocked:
                    continue
                step = math.hypot(di, dk) * (1.0 + costmap.near.get(n, 0.0))
                if cost[c] + step < cost.get(n, math.inf):
                    cost[n], came[n] = cost[c] + step, c
                    heapq.heappush(frontier, (cost[n] + math.hypot(g[0] - n[0], g[1] - n[1]), cost[n], n))
    return None


class Navigator:
    """The costmap, the plan to the goal and the carrot on it, for one car."""

    def __init__(self, lidar, mount, fov):
        self.lidar, self.mount, self.fov = lidar, mount, fov   # mount: the lidar's (forward, left) on the chassis, m
        self.costmap = Costmap()
        self.path, self.carrot, self.goal = None, None, None
        self.replan_in, self.last_scan = 0.0, None
        self.state = "Нет цели"

    def observe(self, car, sensors):
        ranges = sensors.get(self.lidar, {}).get("ranges")
        if not ranges or ranges is self.last_scan or ranges == self.last_scan:
            return
        self.last_scan = ranges
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        forward, left = self.mount
        origin = (car.x + forward * c - left * s, car.z - forward * s - left * c)

        def footprint(x, z):
            dx, dz = x - car.x, z - car.z
            return abs(dx * c - dz * s) < 0.75 and abs(-dx * s - dz * c) < 0.45

        self.costmap.add_scan(ranges, self.fov, origin, car.yaw, footprint)

    def carrot_for(self, car, goal, dt):
        """The point the car should chase now, as path_setpoint gives one: {"position": (x, y, z)}."""
        if goal != self.goal:
            self.goal, self.replan_in = goal, 0.0
        self.replan_in -= dt
        if self.replan_in <= 0:
            self.replan_in = REPLAN_S
            path = plan(self.costmap, (car.x, car.z), (goal[0], goal[2]))
            self.path = path or self.path
            self.state = "Едет по плану" if path else "Пути нет - держит прежний"
        if self.carrot is None:
            self.carrot = (car.x, car.z)
        if self.path:
            ahead = self._ahead(car)
            dx, dz = ahead[0] - self.carrot[0], ahead[1] - self.carrot[1]
            gap = math.hypot(dx, dz)
            move = min(gap, SPEED * dt)
            if gap > 1e-9:
                self.carrot = (self.carrot[0] + dx / gap * move, self.carrot[1] + dz / gap * move)
            if math.hypot(goal[0] - car.x, goal[2] - car.z) < 0.15:
                self.state = "У цели"
        return {"position": (self.carrot[0], goal[1], self.carrot[1])}

    def _ahead(self, car):
        """The point LOOKAHEAD along the plan past the plan's point nearest to the car."""
        nearest = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0] - car.x, self.path[i][1] - car.z))
        left, prev = LOOKAHEAD, self.path[nearest]
        for p in self.path[nearest + 1:]:
            d = math.hypot(p[0] - prev[0], p[1] - prev[1])
            if d >= left:
                f = left / d
                return prev[0] + f * (p[0] - prev[0]), prev[1] + f * (p[1] - prev[1])
            left, prev = left - d, p
        return self.path[-1]
