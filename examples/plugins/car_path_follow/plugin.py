"""Planar target tracking for the Kinetica four-wheel skid-steer car."""
import math
from collections import deque

from kinetica.client import OperationError
from kinetica.plugin import component, draw, field, on_change, on_play, on_tick, path_setpoint, show, ui

from navigation import Navigator


@component(label="Следование за кубом", help="Координаты шасси оцениваются по колёсным энкодерам и IMU. Каждый драйвер использует энкодер своего шарнира.")
class PathFollower:
    goal = field(ref="entity", label="Куб-цель")
    imu = field(ref="imu", label="IMU на шасси")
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
        if goal is None:
            self.phase = "Ожидание куба"
            self.previous_goal = self.previous_tangent = None
            self.speed_trim = self.turn_trim = 0.0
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
        desired_speed = limit(ref_speed * math.cos(angle) + 1.65 * along, -.60, .82)
        desired_rate = limit(self.turn_reference + 2.7 * angle + 3.4 * across, -1.35, 1.35)
        de, dw = desired_speed - self.speed, desired_rate - self.yaw_rate
        self.speed_trim = limit(self.speed_trim + .50 * de * dt, -.24, .24)
        self.turn_trim = limit(self.turn_trim + 1.12 * dw * dt, -.46, .46)
        self.phase = "Следование по пути"
        return self.command(.43 * desired_speed + .38 * de + self.speed_trim,
                            .52 * desired_rate + .68 * dw + self.turn_trim)


cars = []


def navigate(scene, car, dt):
    """A cube without a path is a place to go: the carrot on the plan to it, the cube read from the scene twice a second."""
    car.goal_read_in -= dt
    if car.goal_read_in <= 0:
        car.goal_read_in = 0.5
        try:
            car.goal_place = tuple(value(scene.ed.scene_get(id=car.goal)["lines"], "shape", "position", 3))
        except (OperationError, StopIteration, ValueError):
            car.goal_place = None
    if car.goal_place is None or car.elapsed < 1.0:
        return None
    return car.navigator.carrot_for(car, car.goal_place, dt)


def draw_plan(car, height, scan_height):
    nav = car.navigator
    walls = [(i * 0.1, scan_height, k * 0.1) for i, k in nav.costmap.obstacles()]
    if walls:
        draw.points(f"car/map/{car.owner}", walls, colour="#ff5d5d", size=5)
    if nav.path and len(nav.path) > 1:
        draw.line(f"car/plan/{car.owner}", [(x, height, z) for x, z in nav.path], colour="#5ec8ff")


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
        if car.navigator:
            car.navigator.observe(car, sensors)
            if goal is None:
                goal = navigate(scene, car, dt)
        commands.update(car.step(dt, sensors, goal))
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
                car.phase = car.navigator.state if car.phase == "Следование по пути" else car.phase
            show(phase=car.phase, distance=round(car.distance, 3), x=round(car.x, 3),
                 z=round(car.z, 3), yaw=round(math.degrees(car.yaw), 1))
    return commands
