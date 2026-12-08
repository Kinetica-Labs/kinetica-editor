"""Relative heading from a stationary-calibrated IMU and signed turn control."""
import math

from kinetica.plugin import component, draw, field
from odometry import RelativeYaw
from rate_pid import RatePID


@component(label="Поворот по IMU", help="Калибрует ноль в покое после Пуска. Положительный угол поворачивает вправо.")
class HeadingTurnController:
    angle = field(90.0, unit="°", range=(-180.0, 180.0), label="Угол (+ вправо)")
    imu = field(0, ref="imu", label="IMU на шасси")
    right_front = field(0, ref="joint", label="Правый передний шарнир")
    right_rear = field(0, ref="joint", label="Правый задний шарнир")
    left_front = field(0, ref="joint", label="Левый передний шарнир")
    left_rear = field(0, ref="joint", label="Левый задний шарнир")
    pid = field(False, label="PID угловой скорости")
    angle_kp = field(3.6, unit="1/с", range=(0.2, 7.0), label="Курс Kp")
    rate_kp = field(0.22, range=(0.0, 0.9), label="Скорость Kp")
    rate_ki = field(0.4, range=(0.0, 1.5), label="Скорость Ki")
    rate_kd = field(0.018, range=(0.0, 0.1), label="Скорость Kd")


ANGLE_TOLERANCE = math.radians(0.62)
RATE_TOLERANCE = math.radians(1.3)
MAX_DUTY = 0.48
MAX_RATE = 1.65
MIN_RATE = 0.10


def limit(value, bound):
    return max(-bound, min(value, bound))


class HeadingControl:
    def __init__(self, chassis, sensor, angle, tuning=None, imu=None):
        self.chassis = chassis
        self.sensor = sensor
        self.target = math.radians(angle)
        self.angle_kp = 2.5
        self.pid = None
        if tuning is not None:
            self.angle_kp, kp, ki, kd = tuning
            if not all(math.isfinite(gain) and gain >= 0 for gain in tuning) or self.angle_kp == 0:
                raise ValueError("Коэффициенты PID должны быть конечными и неотрицательными.")
            self.pid = RatePID(kp, ki, kd, MAX_DUTY)
        self.imu = RelativeYaw() if imu is None else imu
        self.phase = "turning" if self.imu.ready else "calibrating"
        self.error_message = ""
        self.rate_integral = 0.0
        self.last_target_rate = 0.0
        self.quiet = 0
        self.still_time = 0.0
        self.breakaway = 0.0
        self.release = 0.0
        self.progress_yaw = self.imu.yaw
        self.holding = False
        self.elapsed = 0.0
        self.duty = 0.0
        self.report_time = 0.0

    @property
    def yaw(self):
        return self.imu.yaw

    @property
    def rate(self):
        return self.imu.rate

    def step(self, sample, dt):
        if self.phase == "fault":
            return 0.0
        try:
            self.duty = self._update(sample, dt)
        except ValueError as error:
            self.phase, self.error_message = "fault", str(error)
            self.duty = 0.0
        return self.duty

    def _update(self, sample, dt):
        step = self.imu.step(sample, dt)
        if self.phase == "calibrating":
            if self.imu.ready:
                self.phase = "turning"
            return 0.0
        return self.advance_turn(step)

    def advance_turn(self, step):
        if not step:
            return self.duty
        rate = self.rate
        if self.phase == "done":
            return 0.0
        self.elapsed += step
        if self.elapsed > 14.0:
            raise ValueError("Заданный угол не достигнут за 14 с.")
        error = self.target - self.yaw
        hold_band = ANGLE_TOLERANCE + (math.radians(0.18) if self.holding else 0.0)
        if abs(error) <= hold_band:
            self.rate_integral = self.last_target_rate = 0.0
            if self.pid:
                self.pid.reset(rate)
                self.holding = True
                self.progress_yaw = self.yaw
                self.release = 0.0
            self.still_time = self.breakaway = 0.0
            self.quiet = self.quiet + 1 if abs(rate) <= RATE_TOLERANCE else 0
            if self.quiet >= 8:
                self.phase = "done"
                return 0.0
            return 0.0 if self.pid and abs(rate) < 0.12 else limit(-0.22 * rate, MAX_DUTY)

        self.holding = False
        self.quiet = 0
        requested = math.copysign(min(MAX_RATE, max(MIN_RATE, self.angle_kp * abs(error))), error)
        if requested * self.last_target_rate < 0:
            self.rate_integral = 0.0
            if self.pid:
                self.pid.reset(rate)
            self.still_time = self.breakaway = 0.0
            self.release = 0.0
            self.progress_yaw = self.yaw
        self.last_target_rate = requested
        rate_error = requested - rate
        feedforward = math.copysign(0.19, requested) + 0.08 * requested
        if self.pid:
            command = self.pid.update(requested, rate, step, feedforward)
            return self._pid_traction(command, error, step)
        self.rate_integral = limit(self.rate_integral + 0.26 * rate_error * step, 0.22)
        command = limit(feedforward + 0.16 * rate_error + self.rate_integral, MAX_DUTY)
        # The four fixed wheels can stick during the last few degrees. A short
        # pulse frees them, then the measured angular rate controls braking.
        if abs(error) < math.radians(4) and abs(rate) < 0.035:
            self.still_time += step
            if self.still_time >= 0.18:
                self.still_time = 0.0
                self.breakaway = 0.055
        else:
            self.still_time = 0.0
        if self.breakaway > 0 and abs(rate) < 0.13:
            self.breakaway -= step
            return math.copysign(max(0.44, abs(command)), requested)
        self.breakaway = 0.0
        return command

    def _pid_traction(self, command, error, step):
        # A held torque can leave the four wheels wedged in static friction.
        # Unload the contacts before one short breakaway pulse.
        if self.release > 0.0:
            self.release -= step
            return 0.0
        if self.breakaway > 0.0:
            self.breakaway -= step
            if abs(self.rate) < 0.16:
                return math.copysign(MAX_DUTY if abs(error) > math.radians(3) else 0.44, error)
            self.breakaway = 0.0
        if abs(self.yaw - self.progress_yaw) > math.radians(0.12):
            self.progress_yaw = self.yaw
            self.still_time = 0.0
        else:
            self.still_time += step
        if self.still_time >= 0.28 and abs(self.rate) < 0.055:
            self.release = 0.045
            self.breakaway = 0.085 if abs(error) > math.radians(3) else 0.055
            self.still_time = 0.0
            self.pid.reset(self.rate)
            return 0.0
        return command

CURRENT_COLOR = "#43d2f6"
TARGET_COLOR = "#ffb64b"
ARROW = ["M 0 -0.019 L 0.74 -0.019 L 0.74 -0.060 L 1 0 L 0.74 0.060 L 0.74 0.019 L 0 0.019 Z"]
AXES = (
    ("x", (0, 0, 0), (0.078, 0, 0), "#ee6b65"),
    ("y", (0, 0, 90), (0, 0.078, 0), "#75d89b"),
    ("z", (0, -90, 0), (0, 0, 0.095), "#7aa9ff"),
)
DRAWINGS = ("board", "chip", "dial", "zero", "zero_text", "error", "current", "target", "status",
            *(key + suffix for key, *_ in AXES for suffix in ("_axis", "_text")))


def polar(radius, angle):
    return radius * math.cos(angle), -radius * math.sin(angle)


def closed_path(points):
    elements = [f"{x:.5f} {y:.5f}" for x, y in points]
    return "M " + " L ".join(elements) + " Z"


def band(radius, half_width, start, span):
    steps = max(2, math.ceil(abs(span) / (math.pi / 18)))
    angles = [start + span * k / steps for k in range(steps + 1)]
    return closed_path([polar(radius + half_width, a) for a in angles] +
                       [polar(radius - half_width, a) for a in reversed(angles)])


def draw_heading(chassis, sensor, target, current=0.0):
    """Draw an IMU triad and a calibrated compass in the chassis plane."""
    draw.fill("heading_board", ["M -0.62 -0.38 L 0.42 -0.38 L 0.58 -0.22 L 0.58 0.38 L -0.62 0.38 Z"],
              object=sensor, at=(0, 0, 0.002), scale=0.040, colour="#153c45",
              stroke="#7fd8e7", stroke_width=0.04)
    draw.fill("heading_chip", ["M -0.23 -0.19 L 0.23 -0.19 L 0.23 0.19 L -0.23 0.19 Z"],
              object=sensor, at=(0, 0, 0.004), scale=0.040, colour="#d5e1ed")
    for key, rotation, endpoint, color in AXES:
        draw.fill(f"heading_{key}_axis", ARROW, object=sensor, turn=rotation, scale=0.067, colour=color)
        draw.label(f"heading_{key}_text", endpoint, key.upper(), object=sensor, space="world", size=11, colour=color)

    error = target - current
    dial = [band(0.17, 0.0024, 0.0, math.tau)]
    for degrees in range(0, 360, 30):
        a = math.radians(degrees) - current
        dial.append(band(0.179 if degrees % 90 == 0 else 0.176, 0.006, a - 0.013, 0.026))
    plane = {"object": chassis, "at": (0, 0.120, 0), "turn": (-90, 0, 0)}
    draw.fill("heading_dial", dial, **plane, colour="#8898ab", opacity=0.88)
    draw.fill("heading_zero", [band(0.18, 0.011, -current - 0.019, 0.038)],
              **plane, colour="#e1e8f0")
    zero_x, zero_y = polar(0.215, -current)
    draw.label("heading_zero_text", (zero_x, 0.12, -zero_y), "0°", object=chassis,
               space="world", size=11, colour="#e1e8f0")
    arc = [band(0.185, 0.003, 0.0, error)] if abs(error) > 0.004 else []
    if arc:
        draw.fill("heading_error", arc, **plane, colour=TARGET_COLOR)
    else:
        draw.clear("heading_error")
    draw.fill("heading_current", ARROW, **plane, scale=0.205, colour=CURRENT_COLOR)
    draw.fill("heading_target", ARROW, object=chassis, at=(0, 0.115, 0),
              turn=(-90, -math.degrees(error), 0), scale=0.24, colour=TARGET_COLOR)


def draw_readout(target, current, rate, phase):
    readout = (f"Цель {math.degrees(target):+.1f}°  ·  Курс {math.degrees(current):+.1f}°\n"
               f"Ошибка {math.degrees(target - current):+.1f}°  ·  Скорость {math.degrees(rate):+.1f}°/с")
    draw.label("heading_status", (0, 0, 0), f"{phase}\n{readout}", title="IMU · относительный курс",
               space="screen", place=(0.025, 0.21), size=16, background=(0.067, 0.092, 0.13, 0.95),
               colour="#edf4fb", stroke=(0.26, 0.82, 0.96))


def clear_heading():
    for key in DRAWINGS:
        draw.clear(f"heading_{key}")
