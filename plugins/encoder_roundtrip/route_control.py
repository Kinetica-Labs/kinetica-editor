"""Drive a planar route, stopping for a separate turn at each corner."""
from dataclasses import dataclass
import math

from kinetica.plugin import component, draw, field

from heading_control import HeadingControl, MAX_DUTY
from odometry import RelativeYaw, WheelOdometry
from straight_control import StraightControl, ZERO, limit


@component(label="Маршрут с поворотами", help="Три прямых от шасси. В точках соединения машинка поворачивает на месте.")
class RouteController:
    first = field(0.65, unit="м", range=(0.25, 1.2), label="Первая прямая")
    right = field(0.55, unit="м", range=(0.25, 1.2), label="Прямая после поворота вправо")
    last = field(0.55, unit="м", range=(0.25, 1.2), label="Последняя прямая")
    max_speed = field(0.32, unit="м/с", range=(0.15, 0.45), label="Предел скорости")
    odometry_scale = field(0.9835, range=(0.85, 1.15), label="Масштаб одометрии")
    imu = field(0, ref="imu", label="IMU на шасси")
    right_front = field(0, ref="joint", label="Правый передний шарнир")
    right_rear = field(0, ref="joint", label="Правый задний шарнир")
    left_front = field(0, ref="joint", label="Левый передний шарнир")
    left_rear = field(0, ref="joint", label="Левый задний шарнир")


STOP_SPEED = 0.017
TURN_TUNING = (3.6, 0.22, 0.40, 0.018)
ARRIVAL_RETRY_TIME = 8.0


def wrapped(angle):
    return math.remainder(angle, math.tau)


def route_points(params):
    first, right, last = (float(params[name]) for name in ("first", "right", "last"))
    if not all(0.25 <= length <= 1.2 for length in (first, right, last)):
        raise ValueError("Каждый участок маршрута должен быть от 0,25 до 1,20 м.")
    return (0.0, 0.0), (first, 0.0), (first, right), (first + last, right)


@dataclass(frozen=True)
class Segment:
    start: tuple
    end: tuple

    @property
    def length(self):
        return math.dist(self.start, self.end)

    @property
    def bearing(self):
        return math.atan2(self.end[1] - self.start[1], self.end[0] - self.start[0])

    def project(self, x, z):
        dx, dz = x - self.start[0], z - self.start[1]
        c, s = math.cos(self.bearing), math.sin(self.bearing)
        return c * dx + s * dz, -s * dx + c * dz


class RouteControl:
    def __init__(self, chassis, sensor, params, scales, reference):
        self.chassis, self.sensor = chassis, sensor
        self.reference = reference
        self.points = route_points(params)
        self.segments = [Segment(a, b) for a, b in zip(self.points, self.points[1:])]
        self.imu = RelativeYaw()
        self.scales = scales
        self.position = WheelOdometry(scales, float(params["odometry_scale"]))
        self.speed = 0.0
        self.leg_speed = float(params["max_speed"])
        self.index = 0
        self.phase = "calibrating"
        self.error_message = ""
        self.report_time = 0.0
        self.quiet = 0.0
        self.trace = [(0.0, 0.0)]
        self.turn = None
        self.turn_origin = self.turn_previous = None
        self.line = self._line()

    @property
    def segment(self):
        return self.segments[self.index]

    def _line(self):
        params = dict(distance=self.segment.length, max_speed=self.leg_speed, position_kp=1.8,
                      odometry_scale=1.0, speed_kp=0.90, speed_ki=1.30, speed_kd=0.025)
        line = StraightControl(self.chassis, self.sensor, params, self.scales, self.reference)
        line.imu = self.imu
        return line

    def step(self, sensors, dt):
        if self.phase in ("done", "fault"):
            return ZERO
        try:
            return self._step(sensors, dt)
        except ValueError as error:
            self.phase, self.error_message = "fault", str(error)
            return ZERO

    def _step(self, sensors, dt):
        fresh = self.imu.step(sensors.get(self.sensor), dt)
        if not self.imu.ready:
            return ZERO
        p = self.position
        previous = (p.along, p.cross)
        p.step(sensors, self.imu.yaw, dt)
        x, z = p.along, p.cross
        self.speed += -math.expm1(-dt / 0.055) * (math.dist(previous, (x, z)) / dt - self.speed)
        if math.dist(self.trace[-1], (x, z)) >= 0.018:
            self.trace.append((x, z))
        if self.phase == "calibrating":
            self.phase = "driving"
        if self.phase == "driving":
            return self._drive(x, z, previous, dt)
        if self.phase == "corner":
            if self._settled(dt, 0.35):
                bearing = self.segments[self.index + 1].bearing
                angle = self.imu.yaw + wrapped(bearing - self.imu.yaw)
                self.turn = HeadingControl(self.chassis, self.sensor, math.degrees(angle), TURN_TUNING, imu=self.imu)
                self.phase = "turning"
            return ZERO
        if self.phase == "turning":
            return self._turn(sensors, fresh, dt)
        if self._settled(dt, 0.22):
            self.index += 1
            self.line = self._line()
            self.turn_origin = self.turn_previous = None
            self.phase = "driving"
        return ZERO

    def _settled(self, dt, duration):
        quiet = self.speed <= STOP_SPEED and abs(self.imu.rate) <= math.radians(3)
        self.quiet = self.quiet + dt if quiet else 0.0
        return self.quiet >= duration

    def _drive(self, x, z, previous, dt):
        segment = self.segment
        p = self.line.position
        old_along, _ = segment.project(*previous)
        p.along, p.cross = segment.project(x, z)
        p.speed += -math.expm1(-dt / 0.045) * ((p.along - old_along) / dt - p.speed)
        if self.line.elapsed >= ARRIVAL_RETRY_TIME:
            # Accept a stopped pose within the waypoint radius if repeated
            # corrections near the endpoint are limited by static friction.
            self.line.position_band = 0.021
            self.line.hold_exit_band = 0.027
        duties = self.line.follow_line(wrapped(self.imu.yaw - segment.bearing), dt)
        if self.line.phase == "holding" and self._settled(dt, 0.20):
            self.quiet = 0.0
            self.phase = "done" if self.index + 1 == len(self.segments) else "corner"
        elif self.line.phase != "holding":
            self.quiet = 0.0
        return duties

    def _turn(self, sensors, fresh, dt):
        turn = self.turn
        duty = turn.duty = turn.advance_turn(fresh)
        if turn.phase == "done":
            self.phase, self.quiet = "departure", 0.0
            return ZERO

        # Average signed counts estimate unwanted translation during a pivot.
        mean = sum(math.copysign(1.0, scale) * sensors[encoder]["count"]
                   for encoder, scale in self.scales) / len(self.scales)
        if self.turn_origin is None:
            self.turn_origin = self.turn_previous = mean
        count_rate = (mean - self.turn_previous) / dt
        self.turn_previous = mean
        margin = min(MAX_DUTY - abs(duty), 0.11, abs(duty) * 0.6)
        balance = limit(-0.00038 * (mean - self.turn_origin) - 0.000035 * count_rate, margin)
        return -duty + balance, -duty + balance, duty + balance, duty + balance


ROUTE_COLOR = "#ffb84b"
TRACE_COLOR = "#48d9f8"
MARKS = ("path", "arrows", "trace", "estimate", "status",
         *(f"{name}_{i}" for i in range(4) for name in ("node", "label")))


def show_route(reference, points, control=None):
    x, z, bearing = reference
    c, s = math.cos(bearing), math.sin(bearing)

    def world(local, height=0.026):
        forward, right = local
        return x + c * forward - s * right, height, z + s * forward + c * right

    # Three closely spaced strokes remain legible at the overview scale.
    path, arrows = [], []
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        dx, dz = (b[0] - a[0]) / length, (b[1] - a[1]) / length

        def segment(along, across):
            return world((a[0] + dx * along - dz * across, a[1] + dz * along + dx * across))

        for offset in (-0.005, 0.0, 0.005):
            path.extend((segment(0, offset), segment(length, offset)))
        for fraction in (0.43, 0.70):
            tip = length * fraction
            arrows.extend((segment(tip - 0.042, -0.024), segment(tip, 0),
                           segment(tip, 0), segment(tip - 0.042, 0.024)))
    draw.segments("route_path", path, colour=ROUTE_COLOR)
    draw.segments("route_arrows", arrows, colour=ROUTE_COLOR)
    labels = ("Старт", "Поворот вправо", "Поворот влево", "Финиш")
    offsets = ((-0.13, 0.0), (0.12, -0.14), (-0.15, 0.15), (0.11, -0.17))
    for index, ((f, r), (df, dr), label) in enumerate(zip(points, offsets, labels)):
        color = "#e7f0fa" if index == 0 else ROUTE_COLOR
        draw.circle(f"route_node_{index}", world((f, r)), 0.058, colour=color)
        draw.label(f"route_label_{index}", world((f + df, r + dr), 0.13), label, colour=color, size=16)

    if control is None:
        draw.clear("route_trace")
        draw.clear("route_estimate")
        status = "Готово к заезду"
        details = f"{sum(math.dist(a, b) for a, b in zip(points, points[1:])):.2f} м  ·  3 прямые  ·  2 поворота"
    else:
        p = control.position
        draw.points("route_trace", [world(p, 0.04) for p in control.trace], colour=TRACE_COLOR, size=3)
        draw.points("route_estimate", [world((p.along, p.cross), 0.075)], colour=TRACE_COLOR, size=9)
        index = control.index
        status = {"calibrating": "Калибровка IMU", "driving": f"Прямая {index + 1} из 3",
                  "corner": f"Остановка в точке {index + 1}",
                  "turning": "Поворот вправо" if index == 0 else "Поворот влево",
                  "departure": "Поворот завершён", "done": "Финиш · машинка остановилась",
                  "fault": control.error_message}[control.phase]
        along, cross = control.segment.project(p.along, p.cross)
        details = (f"Позиция {along:.2f} / {control.segment.length:.2f} м  ·  Увод {cross * 1000:+.0f} мм\n"
                   f"Курс {math.degrees(control.imu.yaw):+.1f}°  ·  Скорость {control.speed:.2f} м/с")
    draw.label("route_status", (0, 0, 0), f"{status}\n{details}", title="ЗАЕЗД ПО МАРШРУТУ",
               space="screen", place=(0.025, 0.21), size=15, background=(0.067, 0.092, 0.13, 0.95),
               colour="#edf4fb", stroke=(1.0, 0.72, 0.29))


def clear_route():
    for key in MARKS:
        draw.clear(f"route_{key}")
