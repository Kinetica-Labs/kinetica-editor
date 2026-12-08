"""Sensor-only heading and planar wheel odometry in the starting frame."""
import math


def vector(sample, name):
    values = sample.get(name)
    if isinstance(values, (tuple, list)) and len(values) == 3:
        if all(isinstance(x, (int, float)) and math.isfinite(x) for x in values):
            return values
    raise ValueError(f"IMU не передаёт корректный сигнал {name}.")


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


class RelativeYaw:
    def __init__(self):
        self.yaw = 0.0
        self.rate = 0.0
        self.last_sample = None
        self.calibration_start = None
        self.accel_sum = [0.0] * 3
        self.gyro_sum = [0.0] * 3
        self.samples = 0
        self.up = None
        self.bias = 0.0
        self.stale = 0.0

    @property
    def ready(self):
        return self.up is not None

    def step(self, sample, dt):
        if not sample or sample.get("problem"):
            raise ValueError("Нет данных IMU.")
        stamp = sample.get("sample_ns")
        if not isinstance(stamp, int) or stamp < 0:
            raise ValueError("У IMU нет времени измерения.")
        if stamp == self.last_sample:
            self.stale += dt
            if self.stale > 0.12:
                raise ValueError("IMU перестала обновляться.")
            return 0.0
        self.stale = 0.0
        step = (stamp - self.last_sample) * 1e-9 if self.last_sample is not None else 0.0
        if step < 0 or step > 0.12:
            raise ValueError("Пропуск измерений IMU.")
        self.last_sample = stamp
        gyro = vector(sample, "gyro")
        if not self.ready:
            self._calibrate(stamp, vector(sample, "accel"), gyro)
            return 0.0
        # Positive heading is right, opposite to positive rotation about up.
        rate = -(dot(gyro, self.up) - self.bias)
        self.yaw += 0.5 * (self.rate + rate) * step
        self.rate = rate
        return step

    def _calibrate(self, stamp, accel, gyro):
        if self.calibration_start is None:
            self.calibration_start = stamp
        if math.sqrt(dot(gyro, gyro)) > math.radians(5):
            raise ValueError("Машинка двигалась при калибровке нуля.")
        for axis in range(3):
            self.accel_sum[axis] += accel[axis]
            self.gyro_sum[axis] += gyro[axis]
        self.samples += 1
        if (stamp - self.calibration_start) * 1e-9 < 0.6:
            return
        accel_norm = math.sqrt(dot(self.accel_sum, self.accel_sum))
        if not 5.0 <= accel_norm / self.samples <= 15.0:
            raise ValueError("Калибровка IMU требует неподвижной опоры.")
        self.up = [x / accel_norm for x in self.accel_sum]
        self.bias = dot(self.gyro_sum, self.up) / self.samples


def wheel_scales(editor, joints, wiring):
    """Metres per raw encoder count, using each wheel's own diameter."""
    scales = []
    for joint, (encoder, _, sign) in zip(joints, wiring):
        link = next(line for line in editor.scene_get(id=joint)["lines"] if line[0] == "link")
        wheel = link[link.index("a") + 1]
        shape = next(line for line in editor.scene_get(id=wheel)["lines"] if line[0] == "shape")
        encoder_spec = next(line for line in editor.scene_get(id=encoder)["lines"] if line[0] == "encoder")
        at = shape.index("size")
        diameter, other = float(shape[at + 1]), float(shape[at + 3])
        lines = int(encoder_spec[encoder_spec.index("lines") + 1])
        if shape[1] != "cylinder" or not math.isclose(diameter, other, rel_tol=0.01) or diameter <= 0 or lines <= 0:
            raise ValueError("Нужны круглые колёса с корректным разрешением энкодеров.")
        scales.append((encoder, sign * math.pi * (diameter + other) / (8 * lines)))
    return scales


class WheelOdometry:
    def __init__(self, scales, distance_scale=1.0):
        self.scales = [(sensor, metres * distance_scale) for sensor, metres in scales]
        self.counts = None
        self.yaw = 0.0
        self.along = 0.0
        self.cross = 0.0
        self.speed = 0.0

    def step(self, sensors, yaw, dt):
        counts = [sensors.get(sensor, {}).get("count") for sensor, _ in self.scales]
        if not all(isinstance(count, int) for count in counts):
            raise ValueError("Пропали отсчёты колёсных энкодеров.")
        if self.counts is not None:
            distance = sum((current - old) * scale
                           for current, old, (_, scale) in zip(counts, self.counts, self.scales)) / len(self.scales)
            middle = 0.5 * (self.yaw + yaw)
            along = distance * math.cos(middle)
            self.along += along
            self.cross += distance * math.sin(middle)
            alpha = -math.expm1(-dt / 0.045)
            self.speed += alpha * (along / dt - self.speed)
        self.counts = counts
        self.yaw = yaw
