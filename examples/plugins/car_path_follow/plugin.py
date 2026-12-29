"""Planar target tracking for the Kinetica four-wheel skid-steer car."""
import math
from collections import deque

from kinetica.client import OperationError
from kinetica.plugin import component, draw, field, on_change, on_play, on_tick, path_setpoint, show, ui

from navigation import Navigator
from rtk import RtkOdometry


@component(label="Следование за кубом", help="Положение шасси оценивается по энкодерам колёс и IMU. При наличии 3D-лидара сканы уточняют перемещение. Каждый привод использует энкодер своего шарнира.")
class PathFollower:
    goal = field(ref="entity", label="Куб-цель")
    imu = field(ref="imu", label="IMU на шасси")
    gnss = field(0, ref="gnss", label="GNSS RTK на шасси",
                 help="Необязательно. Закрепите антенну на шасси. Для коррекции пути нужна точность до 5 см.")
    front_left = field(ref="driver", label="Передний левый привод")
    front_right = field(ref="driver", label="Передний правый привод")
    rear_left = field(ref="driver", label="Задний левый привод")
    rear_right = field(ref="driver", label="Задний правый привод")
    wheel_scale = field(1.0, range=(.7, 1.2), label="Масштаб пути колеса",
                        help="Измеренное перемещение на прямой, делённое на путь по номинальному диаметру.")
    lidar = field(0, ref="lidar", label="Лидар для объезда",
                  help="Лидар на шасси, повёрнутый -90° по X (его z вверх), плоский или 3D. С ним куб без пути - цель: "
                       "машинка строит карту препятствий по сканам и едет в обход, как Nav2; у 3D-лидара в карту идёт "
                       "всё от 15 см над полом до 1,2 м - и ящик ниже кольца плоского.")
    body_length = field(1.5, unit="м", range=(.3, 4.), label="Длина кузова для лидара",
                        help="Эхо внутри кузова - сам робот, не препятствие (фильтр тела, как robot_body_filter в ROS).")
    body_width = field(.9, unit="м", range=(.2, 3.), label="Ширина кузова для лидара")


ui.panel("Движение по пути", ui.value("phase", "Режим"), ui.value("distance", "До куба по одометрии, м"),
         ui.value("x", "Одометрия X, м"), ui.value("z", "Одометрия Z, м"), ui.value("yaw", "Курс по IMU, °"))

SIDES = ("front_left", "front_right", "rear_left", "rear_right")


def limit(x, low, high):
    return min(high, max(low, x))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def value(rows, line, key, count=1):
    row = next(r for r in rows if r[0] == line)
    i = row.index(key) + 1
    return row[i] if count == 1 else row[i:i + count]


@on_change
def draw_heading_arrows(scene):
    """Put direction marks in local +X on the deck and cube, including when the editor is stopped."""
    draw.clear("car/front/")
    pairs = PathFollower.instances(scene)
    if not pairs:
        return
    shells = {}
    for obj in scene.ed.scene_list(kind="entity", tag="body_shell")["objects"]:
        rows = scene.ed.scene_get(id=obj["id"])["lines"]
        mounting = next(r for r in rows if r[0] == "object")
        if "parent" in mounting:
            shells[value(rows, "object", "parent")] = rows
    chevron = ["M 1 0 L -0.70 0.62 L -0.36 0 L -0.70 -0.62 Z"]
    for owner, fields in pairs:
        goal = int(fields.get("goal") or 0)
        for ident, color, nose, fraction in ((owner, "#f2f6ff", .27, .34), (goal, "#76ff8d", .07, .39)):
            if not ident:
                continue
            try:
                rows = shells.get(ident) or scene.ed.scene_get(id=ident)["lines"]
                sx, sy, sz = value(rows, "shape", "size", 3)
            except (OperationError, StopIteration, ValueError):
                continue
            offset = value(rows, "shape", "position", 3) if ident in shells else (0, 0, 0)
            at = (offset[0] + nose * sx, offset[1] + .5 * sy + .004, offset[2])
            draw.fill(f"car/front/{ident}", chevron, object=ident, at=at, turn=(-90, 0, 0),
                      scale=fraction * min(sx, sz), colour=color, stroke="#19212b", stroke_width=.075)


class Car:
    def __init__(self, owner, goal, imu, drivers, encoders, metres_per_count, pose):
        self.owner, self.goal, self.imu = owner, goal, imu
        self.drivers, self.encoders, self.metres_per_count = drivers, encoders, metres_per_count
        self.x, self.z, self.yaw = pose
        self.previous_counts = None
        self.elapsed = self.bias_sum = self.bias_time = 0.0
        self.speed = self.yaw_rate = self.turn_reference = 0.0
        self.speed_trim = self.turn_trim = 0.0
        self.previous_goal = self.previous_tangent = None
        self.phase = "Калибровка IMU"
        self.distance = self.report_time = 0.0
        self.trail = deque(maxlen=650)
        self.navigator = None
        self.rtk = None
        self.flow = 0  # the plan's chevrons: their step along it, 0..4
        self.goal_place, self.goal_read_in = None, 0.0

    @classmethod
    def from_scene(cls, scene, owner, fields):
        # Read installation geometry and the authored start once, before acquiring sensor zeroes.
        def rows(ident):
            return scene.ed.scene_get(id=int(ident))["lines"]
        chassis = rows(owner)
        start = value(chassis, "shape", "position", 3)
        rotation = value(chassis, "shape", "rotation", 3)
        pose = (start[0], start[2], math.radians(rotation[1]))
        mounted = {}
        for obj in scene.ed.scene_list()["objects"]:
            if obj["kind"] == "sensor":
                sensor = rows(obj["id"])
                if any(r[0] == "encoder" for r in sensor):
                    shaft = value(sensor, "object", "parent")
                    mounted[shaft] = (obj["id"], value(sensor, "encoder", "lines"))
        drivers = [int(fields[key]) for key in SIDES]
        encoders, scales = [], []
        for driver in drivers:
            shaft = value(rows(driver), "bridge", "joint")
            encoder, lines = mounted[shaft]
            wheel = rows(value(rows(shaft), "link", "a"))
            diameter = value(wheel, "shape", "size", 3)[0]
            if lines <= 0 or diameter <= 0:
                raise ValueError("У колеса нужны диаметр и разрешение энкодера")
            encoders.append(encoder)
            # On these four installed axes a negative encoder increment rolls the car forward.
            scales.append(-math.pi * diameter * float(fields.get("wheel_scale", 1.0)) / (4 * lines))
        if len(set(drivers)) != 4 or len(set(encoders)) != 4:
            raise ValueError("Для каждого колеса нужны собственные привод и энкодер")
        car = cls(owner, int(fields["goal"]), int(fields["imu"]), drivers, encoders, scales, pose)
        gnss = int(fields.get("gnss") or 0)
        if gnss:
            antenna = rows(gnss)
            mount = next(row for row in antenna if row[0] == "object")
            if "parent" not in mount or value(antenna, "object", "parent") != owner:
                raise ValueError("Закрепите антенну GNSS непосредственно на шасси")
            if value(antenna, "spec", "h_acc_m") > .05:
                raise ValueError("Для коррекции пути нужна точность GNSS до 5 см")
            x, _, z = value(antenna, "pose", "position", 3)
            car.rtk = RtkOdometry(gnss, (x, z))
        lidar = int(fields.get("lidar") or 0)
        if lidar:
            ring = rows(lidar)
            at = value(ring, "pose", "position", 3)
            turn = value(ring, "pose", "rotation", 3)
            if any(abs(a - b) > 1 for a, b in zip(turn, (-90, 0, 0))):
                raise ValueError(f"Лидар повёрнут {turn[0]:g} {turn[1]:g} {turn[2]:g}, нужен -90 0 0 (его z вверх)")
            row = next(r for r in ring if r[0] == "spec")
            spec = dict(zip(row[1::2], row[2::2]))
            car.navigator = Navigator(lidar, (at[0], -at[2]), math.radians(min(float(spec["fov_h_deg"]), 360.0)),
                                      int(float(spec.get("rays_v") or 1)), math.radians(float(spec.get("fov_v_deg") or 0)),
                                      (float(fields.get("body_length") or 1.5) / 2, float(fields.get("body_width") or .9) / 2))
            car.scan_height = start[1] + at[1]  # the map is drawn where the ring cut the walls, not on the floor under them
        return car

    def command(self, forward, turn):
        left, right = -forward + turn, -forward - turn
        divisor = max(1.0, abs(left) / .90, abs(right) / .90)
        return {driver: {"duty": duty / divisor} for driver, duty in zip(self.drivers, (left, right, left, right))}

    def step(self, dt, sensors, goal):
        imu = sensors.get(self.imu, {})
        wheels = [sensors.get(i, {}) for i in self.encoders]
        if (dt <= 0 or not imu.get("gyro") or imu.get("problem") or
                any("count" not in wheel or wheel.get("problem") for wheel in wheels)):
            self.phase = "Ожидание датчиков"
            self.previous_counts = None
            return self.command(0, 0)

        counts = [w["count"] for w in wheels]
        previous_counts, self.previous_counts = self.previous_counts, counts
        self.elapsed += dt
        gyro = imu["gyro"][2]  # The chassis IMU is mounted Z-up.
        if self.elapsed < 1.0 or previous_counts is None:
            if .30 <= self.elapsed < 1.0:
                self.bias_sum += gyro * dt
                self.bias_time += dt
            self.phase = "Калибровка IMU"
            return self.command(0, 0)

        distances = [(n - p) * scale for n, p, scale in zip(counts, previous_counts, self.metres_per_count)]
        ds = sum(distances) / len(distances)
        rate = gyro - self.bias_sum / max(self.bias_time, 1e-8)
        mid = self.yaw + .5 * rate * dt
        self.x += ds * math.cos(mid)
        self.z -= ds * math.sin(mid)
        self.yaw = wrap(self.yaw + rate * dt)
        blend = -math.expm1(-dt / .09)
        self.yaw_rate += blend * (rate - self.yaw_rate)
        self.speed += blend * (ds / dt - self.speed)
        now = imu.get("sample_ns")
        if self.rtk:
            self.rtk.update(self, sensors.get(self.rtk.sensor, {}), now)
        if goal is None:
            self.phase = "Ожидание куба"
            self.previous_goal = self.previous_tangent = None
            self.speed_trim = self.turn_trim = self.turn_reference = 0.0
            return self.command(0, 0)

        x, _, z = goal["position"]
        dx, dz = x - self.x, z - self.z
        self.distance = math.hypot(dx, dz)
        last = self.previous_goal
        self.previous_goal = (x, z)
        if last is None:
            return self.command(0, 0)
        vx, vz = (x - last[0]) / dt, (z - last[1]) / dt
        ref_speed = math.hypot(vx, vz)
        tangent = self.previous_tangent
        if ref_speed > .015:
            tangent = math.atan2(-vz, vx)
        elif self.distance > .04:
            tangent = math.atan2(-dz, dx)
        elif tangent is None:
            tangent = self.yaw
        ref_rate = wrap(tangent - self.previous_tangent) / dt if self.previous_tangent is not None else 0.0
        self.previous_tangent = tangent
        self.turn_reference += blend * (limit(ref_rate, -1.3, 1.3) - self.turn_reference)
        along = dx * math.cos(self.yaw) - dz * math.sin(self.yaw)
        across = -dx * math.sin(self.yaw) - dz * math.cos(self.yaw)
        angle = wrap(tangent - self.yaw)
        along_gain, across_gain = 1.65, 3.4
        steering = angle
        if self.rtk and self.rtk.fresh(now) and not self.rtk.clipped and ref_speed > .015:
            # A fresh absolute fix allows tighter tracking on the moving path.
            along_gain, across_gain = 3.2, 11.
            steering -= .78 * math.atan2(self.rtk.lateral, max(.30, ref_speed))
        desired_speed = limit(ref_speed * math.cos(angle) + along_gain * along, -.60, .82)
        desired_rate = limit(self.turn_reference + 2.7 * steering + across_gain * across, -1.35, 1.35)
        de, dw = desired_speed - self.speed, desired_rate - self.yaw_rate
        self.speed_trim = limit(self.speed_trim + .50 * de * dt, -.24, .24)
        self.turn_trim = limit(self.turn_trim + 1.12 * dw * dt, -.46, .46)
        self.phase = "Следование по пути"
        return self.command(.43 * desired_speed + .38 * de + self.speed_trim,
                            .52 * desired_rate + .68 * dw + self.turn_trim)


cars = []


def navigate(scene, car, dt):
    """A cube without a path is a place to go: the carrot on the plan to it, the cube sampled at 100 ms intervals."""
    car.goal_read_in -= dt
    if car.goal_read_in <= 0:
        car.goal_read_in = 0.10
        try:
            car.goal_place = tuple(value(scene.ed.scene_get(id=car.goal)["lines"], "shape", "position", 3))
        except (OperationError, StopIteration, ValueError):
            car.goal_place = None
    if car.goal_place is None or car.elapsed < 1.0:
        return None
    return car.navigator.carrot_for(car, car.goal_place, dt)


def draw_plan(car, height, scan_height):
    """The map's walls at the lidar's height, and the plan from the car on as a car navigator draws its road: a translucent
    ribbon on the floor with chevrons «›» flowing along it (as the arena's walker draws its own - arena/plugin.py)."""
    nav = car.navigator
    walls = [(i * 0.1, scan_height, k * 0.1) for i, k in nav.costmap.obstacles()]
    if walls:
        draw.points(f"car/map/{car.owner}", walls, colour="#ff5d5d", size=5)
    if not nav.path or len(nav.path) <= 1:
        draw.clear(f"car/plan/{car.owner}")
        draw.clear(f"car/arrows/{car.owner}")
        draw.clear(f"car/target/{car.owner}")
        return
    near = min(range(len(nav.path)), key=lambda i: math.hypot(nav.path[i][0] - car.x, nav.path[i][1] - car.z))
    ahead = smooth([(car.x, car.z)] + list(nav.path[near + 1:]))   # what it has driven is behind it; the grid's steps
                                                                   # smoothed for the eye (the car drives the plan as it is)
    car.flow = (car.flow + 1) % 5
    if len(ahead) > 1:
        pieces = [ahead[k:k + 5] for k in range(0, max(1, len(ahead) - 1), 4)]
        draw.fill(f"car/plan/{car.owner}", [ribbon(p) for p in pieces if len(p) > 1], at=(0, 0.025, 0), turn=(-90, 0, 0),
                  colour="#5ec8ff", opacity=0.3)
        marks = chevrons(ahead, car.flow / 5)
        if marks:
            draw.fill(f"car/arrows/{car.owner}", marks, at=(0, 0.03, 0), turn=(-90, 0, 0), colour="#5ec8ff", opacity=0.6, glow=0.3)


def smooth(path, reach=4, rounds=2):
    """The plan's 10 cm grid steps averaged away for drawing: each point the mean of its neighbours within `reach`, the ends kept."""
    for _ in range(rounds):
        path = [path[0]] + [tuple(sum(c) / len(c) for c in zip(*path[max(0, k - reach):k + reach + 1])) for k in range(1, len(path) - 1)] + [path[-1]]
    return path


def ribbon(path, width=0.08):
    """A path [(x, z)] on the floor as one filled outline `width` metres wide - x the world's x, y its -z (draw.fill turned
    -90° about x)."""
    left, right = [], []
    for k, (x, z) in enumerate(path):
        (ax, az), (bx, bz) = path[max(0, k - 1)], path[min(len(path) - 1, k + 1)]
        n = math.hypot(bx - ax, bz - az) or 1.0
        ox, oz = -(bz - az) / n * width / 2, (bx - ax) / n * width / 2
        left.append((x + ox, z + oz)), right.append((x - ox, z - oz))
    return "M " + " L ".join(f"{x:.3f} {-z:.3f}" for x, z in left + right[::-1]) + " Z"


def chevrons(path, phase, step=0.6, ahead=4.8):
    """Chevrons every `step` m for `ahead` m along the path, shifted on by `phase` of a step: drawn anew they flow on."""
    out, s, k = [], 0.0, 0
    marks = [0.4 + (phase + n) * step for n in range(int(ahead / step))]
    for (ax, az), (bx, bz) in zip(path, path[1:]):
        length = math.hypot(bx - ax, bz - az)
        while k < len(marks) and marks[k] <= s + length:
            f = (marks[k] - s) / max(length, 1e-9)
            px, pz, dx, dz = ax + f * (bx - ax), az + f * (bz - az), (bx - ax) / length, (bz - az) / length
            nx, nz = -dz, dx
            tip, left, right = (px + 0.09 * dx, pz + 0.09 * dz), (px - 0.05 * dx + 0.13 * nx, pz - 0.05 * dz + 0.13 * nz), (px - 0.05 * dx - 0.13 * nx, pz - 0.05 * dz - 0.13 * nz)
            back = lambda p: (p[0] - 0.06 * dx, p[1] - 0.06 * dz)
            out.append("M " + " L ".join(f"{x:.3f} {-z:.3f}" for x, z in (tip, left, back(left), back(tip), back(right), right)) + " Z")
            k += 1
        s += length
        if k >= len(marks):
            break
    return out


@on_play
def start(scene):
    cars.clear()
    for owner, fields in PathFollower.instances(scene):
        cars.append(Car.from_scene(scene, owner, fields))
    if cars:
        draw_heading_arrows(scene)


@on_tick
def track(scene, dt, sensors):
    commands = {}
    for car in cars:
        goal = path_setpoint(car.goal)
        navigating = car.navigator is not None and goal is None
        if car.navigator:
            car.navigator.observe(car, sensors)
            if navigating:
                goal = navigate(scene, car, dt)
        commands.update(car.step(dt, sensors, goal))
        if navigating and car.goal_place is not None and car.navigator.goal is not None:
            car.distance = car.navigator.progress(car)
            if car.phase in ("Следование по пути", "Ожидание куба"):
                car.phase = car.navigator.state
        car.report_time += dt
        if car.report_time >= .20:
            car.report_time = 0.0
            if goal is not None:
                gx, gy, gz = goal["position"]
                car.trail.append((car.x, gy, car.z))
                if len(car.trail) > 1:
                    draw.line(f"car/odometry/{car.owner}", list(car.trail), colour="#ffac49")
                draw.circle(f"car/target/{car.owner}", (gx, gy + .28, gz), .31, colour="#64ff9b")
            if car.navigator:
                draw_plan(car, .05, car.scan_height)
            show(phase=car.phase, distance=round(car.distance, 3), x=round(car.x, 3),
                 z=round(car.z, 3), yaw=round(math.degrees(car.yaw), 1))
    return commands
