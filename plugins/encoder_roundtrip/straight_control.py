"""Hold a signed longitudinal position using encoders and a calibrated gyro."""
import math

from kinetica.plugin import component, draw, field

from odometry import RelativeYaw, WheelOdometry
from rate_pid import RatePID


@component(label="Позиция по прямой", help="Положительная цель впереди от старта, отрицательная сзади.")
class StraightPositionController:
    distance = field(1.0, unit="м", range=(-1.5, 1.5), label="Цель от старта")
    max_speed = field(0.35, unit="м/с", range=(0.05, 0.55), label="Предел скорости")
    odometry_scale = field(0.9835, range=(0.85, 1.15), label="Масштаб одометрии")
    position_kp = field(1.8, unit="1/с", range=(0.5, 5.0), label="Позиция Kp")
    speed_kp = field(0.90, range=(0.1, 2.5), label="Скорость Kp")
    speed_ki = field(1.30, range=(0.0, 3.0), label="Скорость Ki")
    speed_kd = field(0.025, range=(0.0, 0.15), label="Скорость Kd")
    imu = field(0, ref="imu", label="IMU на шасси")
    right_front = field(0, ref="joint", label="Правый передний шарнир")
    right_rear = field(0, ref="joint", label="Правый задний шарнир")
    left_front = field(0, ref="joint", label="Левый передний шарнир")
    left_rear = field(0, ref="joint", label="Левый задний шарнир")


ZERO = (0.0,) * 4
POSITION_BAND = 0.0065
HOLD_EXIT_BAND = 0.009


def limit(value, bound):
    return max(-bound, min(bound, value))


class StraightControl:
    def __init__(self, chassis, sensor, params, scales, reference, *,
                 position_band=POSITION_BAND, hold_exit_band=HOLD_EXIT_BAND):
        self.chassis = chassis
        self.sensor = sensor
        self.target = float(params["distance"])
        self.max_speed = float(params["max_speed"])
        self.position_kp = float(params["position_kp"])
        scale = float(params["odometry_scale"])
        gains = tuple(float(params[key]) for key in ("speed_kp", "speed_ki", "speed_kd"))
        if (not -1.5 <= self.target <= 1.5 or not 0.05 <= self.max_speed <= 0.55
                or not 0.85 <= scale <= 1.15 or not 0.5 <= self.position_kp <= 5.0
                or any(not math.isfinite(g) or g < 0.0 for g in gains)):
            raise ValueError("Проверьте параметры позиции и скорости.")
        self.reference = reference
        self.position_band = position_band
        self.hold_exit_band = hold_exit_band
        self.imu = RelativeYaw()
        self.position = WheelOdometry(scales, scale)
        self.velocity_pid = RatePID(*gains, maximum=0.35)
        self.heading_pid = RatePID(0.22, 0.40, 0.018, maximum=0.12)
        self.phase = "calibrating"
        self.error_message = ""
        self.speed_request = 0.0
        self.quiet = 0
        self.elapsed = 0.0
        self.report_time = 0.0
        self.coasting = False
        self.progress_at = 0.0
        self.still_time = 0.0

    def step(self, sensors, dt):
        if self.phase == "fault":
            return ZERO
        try:
            return self._update(sensors, dt)
        except ValueError as error:
            self.phase, self.error_message = "fault", str(error)
            return ZERO

    def _update(self, sensors, dt):
        self.imu.step(sensors.get(self.sensor), dt)
        if not self.imu.ready:
            return ZERO
        position = self.position
        position.step(sensors, self.imu.yaw, dt)
        return self.follow_line(self.imu.yaw, dt)

    def follow_line(self, relative_yaw, dt):
        position = self.position
        error = self.target - position.along
        if self.phase == "calibrating":
            self.phase = "driving"
        if self.phase == "holding":
            if abs(error) <= self.hold_exit_band:
                return ZERO
            self.velocity_pid.reset(position.speed)
            self.heading_pid.reset(self.imu.rate)
            self.phase, self.elapsed, self.quiet = "driving", 0.0, 0
            self.coasting = False
            self.progress_at, self.still_time = position.along, 0.0
        self.elapsed += dt
        if self.elapsed > 14.0:
            raise ValueError("Позиция не достигнута за 14 с.")

        if self.coasting or abs(error) <= self.position_band:
            self.coasting = True
            self.speed_request = 0.0
            self.quiet = self.quiet + 1 if abs(position.speed) < 0.014 else 0
            if self.quiet >= 9:
                if abs(error) <= self.hold_exit_band:
                    self.phase = "holding"
                else:
                    self.coasting = False
                    self.quiet = 0
                    self.progress_at, self.still_time = position.along, 0.0
                    self.velocity_pid.reset(position.speed)
            self.heading_pid.reset(self.imu.rate)
            return ZERO

        drive = self._approach(error, dt)
        if not drive:
            self.heading_pid.reset(self.imu.rate)
            return ZERO

        # Correct cross-track error while moving and bring the heading back to
        # the starting course as the remaining distance approaches zero.
        direction = math.copysign(1.0, error)
        course = limit(-direction * math.atan2(position.cross, 0.24), 0.12)
        course *= min(1.0, abs(error) / 0.10)
        yaw_rate = limit(3.6 * (course - relative_yaw), 0.55)
        steer = limit(self.heading_pid.update(yaw_rate, self.imu.rate, dt, 0.08 * yaw_rate), abs(drive) * 0.4)
        return drive - steer, drive - steer, drive + steer, drive + steer

    def _approach(self, error, dt):
        # Distance sets speed, limited so the carriage can brake before the point.
        speed = min(self.max_speed, math.sqrt(1.35 * abs(error)), max(0.025, self.position_kp * abs(error)))
        target = math.copysign(speed, error)
        if self.speed_request * target < 0 or abs(target) < abs(self.speed_request):
            self.speed_request = target
        else:
            self.speed_request += limit(target - self.speed_request, 0.80 * dt)
        feedforward = 0.26 * self.speed_request + math.copysign(0.10, self.speed_request)
        drive = self.velocity_pid.update(self.speed_request, self.position.speed, dt, feedforward)
        if abs(self.position.along - self.progress_at) > 0.00055 or abs(self.position.speed) > 0.01:
            self.progress_at, self.still_time = self.position.along, 0.0
        else:
            self.still_time += dt
        if self.still_time >= 0.28:
            self.still_time = 0.0
            return math.copysign(max(0.22, abs(drive)), error)
        return drive


MARKS = ("line", "line_left", "line_right", "arrow_1", "arrow_2", "arrow_3", "start", "start_label",
         "target", "goal_label", "estimate", "readout")


def reference_from(lines):
    block = next(line for line in lines if line[0] == "shape")
    pos = block.index("position")
    rot = block.index("rotation")
    x, _, z = map(float, block[pos + 1:pos + 4])
    _, y, z_rotation = map(math.radians, block[rot + 1:rot + 4])
    yaw = math.atan2(-math.sin(y), math.cos(y) * math.cos(z_rotation))
    return x, z, yaw


def draw_straight(reference, distance, along=0.0, cross=0.0, speed=0.0, yaw=0.0, phase="Исходное положение"):
    x, z, bearing = reference
    cosine, sine = math.cos(bearing), math.sin(bearing)

    def point(forward, lateral=0.0, height=0.018):
        return x + forward * cosine - lateral * sine, height, z + forward * sine + lateral * cosine

    start, goal = point(0.0), point(distance)
    route_colour = "#ffb84b"
    draw.line("straight_line", [start, goal], colour=route_colour)
    for key, offset in (("line_left", -0.004), ("line_right", 0.004)):
        draw.line(f"straight_{key}", [point(0.0, offset), point(distance, offset)], colour=route_colour)
    if abs(distance) >= 0.18:
        length = math.copysign(min(0.047, abs(distance) * 0.13), distance)
        for index in range(1, 4):
            tip = distance * index / 4
            draw.line(f"straight_arrow_{index}", [point(tip - length, -0.026), point(tip),
                                                   point(tip - length, 0.026)], colour=route_colour)
    else:
        for index in range(1, 4):
            draw.clear(f"straight_arrow_{index}")
    draw.circle("straight_start", start, 0.066, colour="#cbd8e5")
    draw.label("straight_start_label", point(0, 0.29, 0.04), "Старт", colour="#ecf2f7", size=16)
    draw.circle("straight_target", goal, 0.069, colour=route_colour)
    draw.label("straight_goal_label", point(distance, 0.10, 0.052), f"Финиш {distance:+.2f} м", colour="#ffbf64", size=16)
    draw.points("straight_estimate", [point(along, cross)], colour="#43d2f6", size=8)
    message = (f"{phase}\n"
               f"Цель {distance:+.3f} м  ·  Позиция {along:+.3f} м\n"
               f"Ошибка {(distance - along) * 1000:+.1f} мм  ·  Скорость {speed:+.2f} м/с\n"
               f"Курс {math.degrees(yaw):+.1f}°  ·  Увод {cross * 1000:+.1f} мм")
    draw.label("straight_readout", (0, 0, 0), message, title="Позиция по энкодерам и IMU",
               space="screen", place=(0.025, 0.25), size=15,
               background=(0.067, 0.092, 0.13, 0.95), colour="#edf4fb", stroke=(0.26, 0.82, 0.96))


def clear_straight():
    for key in MARKS:
        draw.clear(f"straight_{key}")
