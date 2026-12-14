"""Two-wheel balance and planar position feedback. Only the setpoint comes from the editor."""

from math import atan2, cos, hypot, pi, radians, sin

from kinetica.client import OperationError
from kinetica.plugin import component, field, on_play, on_tick, path_setpoint


@component(
    label="Баланс и следование за кубом",
    help="Наклон и курс по IMU, путь по двум энкодерам. Тянуть куб в плоскости XZ.",
)
class LumiFollow:
    goal = field(ref="entity", label="Куб-цель")
    imu = field(ref="imu", label="IMU на шасси")
    fix = field(ref="gnss", label="Коррекция положения · RTK")
    right = field(ref="driver", label="Правый привод")
    left = field(ref="driver", label="Левый привод")
    right_encoder = field(ref="encoder", label="Правый энкодер")
    left_encoder = field(ref="encoder", label="Левый энкодер")
    jack = field(ref="joint", label="Сервопривод упора")
    neck = field(ref="joint", label="Поворот головы")


def clamp(x, maximum):
    return max(-maximum, min(x, maximum))


def values(scene, ident, line, key, count):
    row = next(r for r in scene.ed.scene_get(id=ident)["lines"] if r[0] == line)
    i = row.index(key) + 1
    return row[i : i + count]


class Balance:
    def __init__(self, x=0, z=0, yaw=0, pitch=0, lines=1024, radius=0.053):
        self.x, self.z, self.yaw, self.pitch = x, z, yaw, pitch
        self.radius = radius
        self.tick_m = 2 * pi * radius / (4 * lines)
        self.last = self.goal = None
        self.read_in = self.speed = self.turn = self.head = self.demand = 0.0
        self.age = 0.0
        self.fix_time = -1
        self.zero = yaw
        self.heading_trim = 0.0
        self.pitch_correction = 0.0
        self.holding = False
        self.prop = self.wait = self.cool = self.lifting = 0.0
        self.tries = 0
        self.rest_time = 0.0
        self.back_angle = None
        self.fallen = False
        self.upright = self.guarded = 0.0
        self.stuck = self.brake = self.settle = 0.0
        self.previous_goal = None
        self.vx = self.vz = 0.0

    def update(self, dt, imu, right, left, goal, fix, path=False):
        if (
            dt <= 0
            or not imu.get("gyro")
            or not imu.get("accel")
            or "count" not in right
            or "count" not in left
            or any(s.get("problem") for s in (imu, right, left))
        ):
            self.last = None
            return 0.0, 0.0, self.head
        self.age += dt
        self.cool = max(0.0, self.cool - dt)
        if not self.lifting:
            self.prop = min(0.0, self.prop + 2.5 * dt)
        if not self.fallen and not self.cool:
            self.tries = 0
        rate, _, yaw_rate = imu.get("rate", imu["gyro"])
        ax, ay, az = imu["accel"]
        resting_back = (
            ay < -7.0
            and abs(ax) < 3.8
            and az > -2.5
            and abs(hypot(ax, ay, az) - 9.81) < 0.9
            and max(abs(v) for v in imu["gyro"]) < 0.32
        )
        self.rest_time = self.rest_time + dt if resting_back else 0.0
        if self.rest_time > 0.16 and not self.lifting:
            self.fallen = True
            self.back_angle = atan2(ay, az)
        if self.back_angle is not None:
            rate = imu["gyro"][0]
            self.back_angle += rate * dt
        counts = (right["count"] + left["count"]) * 0.5
        delta = 0 if self.last is None else counts - self.last
        self.last = counts
        # Encoders read the shafts relative to the pitching chassis.
        ds = delta * self.tick_m + rate * dt * self.radius
        speed = ds / dt
        self.speed, last_speed = speed, self.speed
        q = imu.get("orientation")
        if q:
            # Z-up IMU, mounted -90 degrees around X. Project forward (-sensor Y)
            # onto the ground for heading, and gravity onto sensor Y/Z for pitch.
            w, i, j, k = q
            heading = self.zero + atan2(2 * (w * k - i * j), 1 - 2 * (i * i + k * k))
            tilt = atan2(2 * (w * i + j * k), 1 - 2 * (i * i + j * j))
            # Use the full tilt of the IMU's up axis so a sideways fall counts too.
            up = 1 - 2 * (i * i + j * j)
            if self.back_angle is not None:
                # A fall during gyro calibration can corrupt the fused pitch. Reacquire
                # gravity at rest, then propagate with the raw gyro until fusion agrees.
                error = atan2(sin(tilt - self.back_angle), cos(tilt - self.back_angle))
                if abs(error) < 0.065 and abs(rate - imu.get("rate", imu["gyro"])[0]) < 0.08:
                    self.back_angle = None
                else:
                    if not self.fallen and abs(rate) < 0.25 and abs(az - 9.81) < 0.7 and abs(ay) < 2:
                        self.back_angle += 0.75 * dt * (atan2(ay, az) - self.back_angle)
                    tilt = self.back_angle
                    up = cos(tilt)
            if self.back_angle is not None:
                # During startup the attitude solution can carry the impact as a
                # bias. Integrate yaw from the raw gyro, referenced to the compass.
                yaw_rate = imu["gyro"][2]
                heading = self.yaw + yaw_rate * dt - self.heading_trim
            if up < cos(radians(40)):
                self.fallen = True
            if self.fallen:
                # A spinning wheel on its side is not odometry. Keep the actual destination.
                self.demand = self.turn = self.speed = self.pitch_correction = 0.0
                self.vx = self.vz = self.stuck = self.brake = 0.0
                self.holding = False
                self.previous_goal = None
                self.pitch, self.yaw = tilt, heading + self.heading_trim
                if fix.get("position") and not fix.get("problem"):
                    self.x, _, self.z = fix["position"]
                    self.fix_time = fix["sample_ns"]
                self.head += clamp(-self.head, 2.4 * dt)
                stable = up > cos(radians(4)) and abs(speed) < 0.08 and max(abs(v) for v in imu["gyro"]) < 0.25
                self.upright = self.upright + dt if stable else 0.0
                # With the robot on its back the wheels may be clear of the floor.
                # Centre the neck and wait for the impact to settle before extending.
                resting = (
                    self.rest_time > 0.16
                    and tilt < -0.65
                    and up > -0.25
                    and not self.cool
                    and max(abs(v) for v in imu["gyro"]) < 0.35
                    and abs(self.head) < 0.02
                )
                self.wait = self.wait + dt if resting else 0.0
                if not self.lifting and self.wait > 0.38 and self.tries < 3:
                    self.lifting = dt
                    self.tries += 1
                if self.lifting:
                    self.lifting += dt
                    self.prop = max(
                        -2.046, self.prop - dt * (1.55 if self.prop > -1.42 else 0.68 if self.prop > -1.74 else 0.35)
                    )
                    if self.lifting > 4.0:
                        self.lifting = self.wait = 0.0
                        self.cool = 2.0
                        return 0.0, 0.0, self.head
                    if tilt < -0.052 or up < 0.97:
                        return 0.0, 0.0, self.head
                    self.cool = 3.0
                    self.lifting = self.wait = 0.0
                    self.guarded = 0.0
                elif self.upright < 0.25:
                    return 0.0, 0.0, self.head
                else:
                    self.guarded = 3.0
                self.fallen = False
                self.upright = 0.0
                speed = last_speed = ds = 0.0
                self.settle = 0.95
            # Compensate the transient caused by acceleration in the IMU gravity update.
            self.pitch_correction += 1.2 * ((speed - last_speed) / 9.81 - dt * self.pitch_correction)
            self.pitch = tilt + self.pitch_correction
            self.yaw = heading + self.heading_trim
            if imu.get("mag"):
                mx, my, mz = imu["mag"]
                compass = atan2(-my * cos(self.pitch) + mz * sin(self.pitch), mx)
                offset = compass - self.yaw
                correction = dt * 0.45 * atan2(sin(offset), cos(offset))
                self.heading_trim += correction
                if self.back_angle is not None:
                    self.yaw += correction
        else:
            # Hold the chassis upright while the filter estimates its zero.
            self.pitch += rate * dt
            self.yaw += yaw_rate * dt
        mid = self.yaw - 0.5 * yaw_rate * dt
        self.x += ds * sin(mid)
        self.z += ds * cos(mid)
        # Slow absolute fixes re-anchor wheel odometry after sliding sideways.
        if fix.get("position") and not fix.get("problem") and fix["sample_ns"] > self.fix_time:
            self.fix_time = fix["sample_ns"]
            fx, _, fz = fix["position"]
            age = clamp((imu["sample_ns"] - self.fix_time) * 1e-9, 0.16)
            self.x += 0.28 * (fx + age * speed * sin(self.yaw) - self.x)
            self.z += 0.28 * (fz + age * speed * cos(self.yaw) - self.z)
        if self.age < 0.10:
            return 0.0, 0.0, 0.0
        if self.fallen:
            return 0.0, 0.0, self.head
        # At the bumper the wheels saturate. Let them slow down before catching the lean again.
        self.stuck = self.stuck + dt if abs(speed) > 0.62 else 0.0
        if self.stuck > 0.32:
            self.stuck = 0.0
            self.brake, self.settle = 0.35, 0.6
            self.demand = self.turn = 0.0
        if self.brake > 0.0:
            self.brake -= dt
            return 0.0, 0.0, self.head
        if not q or self.settle > 0:
            self.settle = max(0.0, self.settle - dt)
            goal = None
        dx, dz = (goal[0] - self.x, goal[2] - self.z) if goal else (0.0, 0.0)
        # Velocity feedforward for a continuous path. A hand-placed jump is a new point.
        if path and self.previous_goal and goal:
            vx = (goal[0] - self.previous_goal[0]) / dt
            vz = (goal[2] - self.previous_goal[2]) / dt
            if hypot(vx, vz) > 0.35:
                self.vx = self.vz = 0.0
            else:
                self.vx += 0.19 * (vx - self.vx)
                self.vz += 0.19 * (vz - self.vz)
            dx += 0.985 * self.vx
            dz += 0.985 * self.vz
        self.previous_goal = goal if path else None
        along = dx * sin(self.yaw) + dz * cos(self.yaw)
        across = dx * cos(self.yaw) - dz * sin(self.yaw)
        distance = hypot(dx, dz)
        self.holding = distance < (0.031 if self.holding else 0.014)
        angle = 0.0 if self.holding else atan2(across, along)
        if distance < 0.07 and abs(angle) > pi / 2:
            angle = atan2(-across, -along)
        # Keep the balance loop active even when the destination is reached.
        alignment = max(0.0, cos(angle))
        reach = clamp(along, 0.15) * (alignment if path else alignment**5)
        self.demand += clamp(reach - self.demand, dt * 0.55)
        target_ticks = round(counts + self.demand / self.tick_m)
        error_ticks = target_ticks - counts
        # Discrete LQR near upright, 60 Hz. Positive drive catches a forward lean.
        drive = clamp(-3.3 * self.tick_m * error_ticks + 4.26 * speed + 4.36 * self.pitch + 0.62 * rate, 0.94)
        # In a hand the chassis cannot lean freely. Avoid speed feedback running away
        # until the base can balance on its own.
        if self.guarded > 0:
            self.guarded -= dt
            drive = clamp(drive, 0.26)
        self.turn += clamp(clamp(0.45 * angle - 0.085 * yaw_rate, 0.24) - self.turn, dt * 1.5)
        turn = clamp(self.turn, 1 - abs(drive))
        self.head += clamp(clamp(angle, 0.9) - self.head, dt * 1.4)
        return drive + turn, drive - turn, self.head


robots = []


@on_play
def start(scene):
    robots.clear()
    for owner, f in LumiFollow.instances(scene):
        x, _, z = values(scene, owner, "shape", "position", 3)
        pitch, yaw, _ = values(scene, owner, "shape", "rotation", 3)
        lines = [values(scene, int(f[k]), "encoder", "lines", 1)[0] for k in ("right_encoder", "left_encoder")]
        if lines[0] != lines[1] or lines[0] <= 0:
            raise ValueError("Нужны два одинаковых энкодера")
        robots.append((Balance(x, z, radians(yaw), radians(pitch), lines[0]), f))


@on_tick
def follow(scene, dt, sensors):
    commands = {}
    for robot, f in robots:
        goal_id = int(f["goal"])
        ref = path_setpoint(goal_id)
        robot.read_in -= dt
        if ref is not None:
            robot.goal = ref["position"]
            robot.read_in = 0.0
        elif robot.read_in <= 0:
            try:
                robot.goal = values(scene, goal_id, "shape", "position", 3)
            except (OperationError, StopIteration, ValueError):
                robot.goal = None
            robot.read_in = 0.08
        packets = [sensors.get(int(f[k]), {}) for k in ("imu", "right_encoder", "left_encoder")]
        right, left, head = robot.update(dt, *packets, robot.goal, sensors.get(int(f["fix"]), {}), ref is not None)
        commands[int(f["right"])] = {"duty": right}
        commands[int(f["left"])] = {"duty": left}
        commands[int(f["jack"])] = {"target": robot.prop}
        commands[int(f["neck"])] = {"target": head}
    return commands
