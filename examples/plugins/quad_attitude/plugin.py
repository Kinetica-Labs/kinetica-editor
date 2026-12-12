"""IMU attitude control and optional free-flight position guidance for the 20 cm Kinetica quad.

All attitude calculations use the chip's right-handed forward/left/up axes.
The stand follows a cube's attitude. Free flight follows its centre and horizontal heading.
"""
import math
from functools import lru_cache

from kinetica.client import OperationError
from kinetica.plugin import component, draw, field, on_change, on_play, on_tick, path_setpoint, show, ui
from voxel_map import Navigator, centre as voxel_centre


@component(label="Ориентация по IMU", help="Вращайте куб-цель кольцами гизмо во время пуска. Без куба задайте углы относительно старта. Начинайте с неподвижного горизонтального корпуса.")
class AttitudeHold:
    goal = field(0, ref="entity", label="Куб-цель", help="Прозрачная цель этого корпуса. Её ориентация задаёт команду по трём осям.")
    feedback = field("PD", choices=("PD", "LQR"), label="Регулятор")
    roll = field(12.0, unit="°", range=(-180.0, 180.0), label="Крен")
    pitch = field(-8.0, unit="°", range=(-89.0, 89.0), label="Тангаж")
    yaw = field(25.0, unit="°", range=(-180.0, 180.0), label="Курс от старта")
    imu = field(ref="imu", label="IMU в центре, повёрнут -90° по X (его z вверх)")
    thrust_1 = field(ref="force", label="Тяга 1 — сзади слева")
    thrust_2 = field(ref="force", label="Тяга 2 — спереди слева")
    thrust_3 = field(ref="force", label="Тяга 3 — спереди справа")
    thrust_4 = field(ref="force", label="Тяга 4 — сзади справа")
    moment_1 = field(ref="force", label="Момент 1 — винта сзади слева")
    moment_2 = field(ref="force", label="Момент 2 — винта спереди слева")
    moment_3 = field(ref="force", label="Момент 3 — винта спереди справа")
    moment_4 = field(ref="force", label="Момент 4 — винта сзади справа")
    thrust_labels = field(True, label="Подписи тяги", help="Тяга каждого винта числом у его конца. Выключите для показа: линии пути и карта остаются")


@component(label="Полёт к точке", help="Стрелками перемещайте куб. Кольцом вокруг мировой оси Y задавайте курс. Наклоном и тягой управляет регулятор. Координаты и скорость даёт приёмник GNSS с RTK, ориентацию и курс — IMU от стартовой позы, как у PX4: регулятор не видит истину.")
class PositionHold:
    goal = field(ref="entity", label="Куб назначения")
    gnss = field(ref="gnss", label="GNSS на корпусе")
    tilt_limit = field(5.0, unit="°", range=(1., 30.), label="Предельный наклон")
    lidar = field(0, ref="lidar", label="Лидар для облёта", help="3D-лидар на корпусе, повёрнут -90° по X (его z вверх): из его точек карта препятствий, вокруг них путь к кубу - сбоку, сверху или через проём. Без лидара дрон летит к кубу по прямой.")


@component(label="Аэродинамика винта", help="Тяга и момент сопротивления зависят от фактической угловой скорости лопасти относительно корпуса. Коэффициенты Гурьянова, таблица 1.")
class Rotor:
    shaft = field(ref="joint", label="Мотор шарнира")
    thrust = field(ref="force", label="Тяга на корпусе")
    drag = field(ref="force", label="Момент воздуха на винте")


ui.panel("Ориентация", ui.value("phase", "Состояние"), ui.value("source", "Источник задания"),
         ui.value("roll", "Крен, °"), ui.value("pitch", "Тангаж, °"),
         ui.value("yaw", "Курс корпуса, °"), ui.value("yaw_ref", "Заданный курс, °"),
         ui.value("q", "Кватернион (w, x, y, z)"), ui.value("error_deg", "Ошибка ориентации, °"),
         ui.value("distance", "До центра куба, м"), ui.value("avoidance", "Облёт"), ui.value("rotor_rpm", "Винты 1–4, об/мин"),
         ui.chart("Оценка ориентации", {"roll": "Крен", "pitch": "Тангаж", "yaw": "Курс"}, unit="°"))

GRAVITY = 9.81
ARM = 0.10
MASS = 0.40
HEIGHT = 0.03
INERTIA_XY = MASS * ((2 * ARM) ** 2 + HEIGHT ** 2) / 12
INERTIA_Z = MASS * (2 * ARM) ** 2 / 6
MOMENT_PER_NEWTON = 0.01  # N m per N of thrust, illustrative rotor coefficient
TRIM = MASS * GRAVITY / 4
MAX_THRUST = 2.0
# Gurianov, §1.3 (5–8), table 1: F = k ω², aerodynamic drag = -b ω |ω|; ω in rad/s.
ROTOR_K = 1.4851e-5
ROTOR_B = 0.7426e-6
MIN_ROTOR_RATE, MAX_ROTOR_RATE = 126.0, 490.0
# x, z in the editor's horizontal plane; the last sign is the reaction on the frame.
CORNERS = ((-1, -1, 1), (1, -1, -1), (1, 1, 1), (-1, 1, -1))
CALIBRATION_S = 1.25
LQR_TILT = (18.0, 1.0)
LQR_YAW = (18.0, 1.0)
MAX_RATE = math.radians(165)  # two thirds of a gyro of ±250 °/s, when the IMU's spec says none (Stand.max_rate reads it)


def mul(p, q):
    """Hamilton product, scalar first."""
    a, b, c, d = p
    w, x, y, z = q
    return (a*w - b*x - c*y - d*z, a*x + b*w + c*z - d*y,
            a*y - b*z + c*w + d*x, a*z + b*y - c*x + d*w)


def conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def unit(v):
    norm = math.hypot(*v)
    return tuple(x / norm for x in v)


def from_rpy(roll, pitch, yaw):
    r, p, y = [math.radians(a) / 2 for a in (roll, pitch, yaw)]
    return mul(mul((math.cos(y), 0, 0, math.sin(y)), (math.cos(p), 0, math.sin(p), 0)),
               (math.cos(r), math.sin(r), 0, 0))


def editor_turn(xyz):
    """Map the editor's Ry Rx Rz orientation into the stand's forward/left/up IMU axes."""
    x, y, z = [math.radians(a) / 2 for a in xyz]
    return mul(mul((math.cos(y), 0, 0, math.sin(y)), (math.cos(x), math.sin(x), 0, 0)),
               (math.cos(z), 0, -math.sin(z), 0))


def shape_field(scene, ident, key):
    return scene.ed.scene_get(id=ident, line="shape", key=key, count=3)["values"]


def heading(q):
    """Azimuth of the forward axis in the horizontal plane, radians about world up."""
    w, x, y, z = q
    forward, left = 1-2*(y*y+z*z), 2*(x*y+w*z)
    if math.hypot(forward, left) < 1e-5:
        return None
    return math.atan2(left, forward)


@on_change
def mark_front(scene):
    """A small +X chevron makes quarter turns of the symmetric cube and box distinguishable."""
    draw.clear("quad/front/")
    chevron = ["M 1 0 L -0.55 0.59 L -0.23 0 L -0.55 -0.59 Z"]
    goals = {owner: values.get("goal") for owner, values in AttitudeHold.instances(scene)}
    goals.update((owner, values.get("goal")) for owner, values in PositionHold.instances(scene))
    for owner, goal in goals.items():
        goal = int(goal or 0)
        if not goal:
            continue
        for ident, color in ((goal, (0.48, 1.0, 0.63)), (owner, (0.90, 0.95, 1.0))):
            try:
                x, y, z = shape_field(scene, ident, "size")
            except OperationError:
                continue
            draw.fill(f"quad/front/{ident}", chevron, object=ident,
                      at=(0.33*x, 0.5*y + 0.0003, 0), turn=(-90, 0, 0), scale=0.15*min(x, z),
                      colour=color, stroke=(0.07, 0.13, 0.18), stroke_width=0.06)


def to_rpy(q):
    w, x, y, z = q
    return tuple(map(math.degrees, (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                                    math.asin(max(-1.0, min(1.0, 2*(w*y-z*x)))),
                                    math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


@lru_cache(maxsize=32)
def lqr_gains(dt, frequency, damping):
    """Discrete Riccati recursion for [angle, rate] driven by angular acceleration held for dt."""
    b0, b1 = 0.5 * dt * dt, dt
    q_angle = frequency**4
    q_rate = (4*damping*damping - 2) * frequency**2
    p00, p01, p11 = q_angle, 0.0, q_rate
    for _ in range(2048):
        g0, g1 = b0*p00 + b1*p01, b0*p01 + b1*p11
        s = 1 + b0*g0 + b1*g1
        k_angle, k_rate = g0/s, (dt*g0 + g1)/s
        # A^T P A - A^T P B K + Q, with A = [[1, dt], [0, 1]], R = 1.
        n00 = p00 + q_angle - s*k_angle*k_angle
        n01 = dt*p00 + p01 - s*k_angle*k_rate
        n11 = dt*dt*p00 + 2*dt*p01 + p11 + q_rate - s*k_rate*k_rate
        if max(abs(n00-p00), abs(n01-p01), abs(n11-p11)) <= 1e-12*max(n00,n11):
            break
        p00, p01, p11 = n00, n01, n11
    return k_angle, k_rate


def rotation_vector(q):
    """Shortest rotation, in radians; q and -q describe the same attitude."""
    sine = math.hypot(*q[1:])
    scale = 2*math.atan2(sine, abs(q[0]))/sine if sine > 1e-12 else 2.0
    return tuple(math.copysign(scale, q[0])*v for v in q[1:])


def lqr_moment(error, omega, dt, tilt, yaw, max_rate=MAX_RATE, reference_rate=(0., 0., 0.)):
    """Track attitude and rate in the IMU frame; return three body torques in N m."""
    period = round(dt, 6)
    xy = lqr_gains(period, *tilt)
    z = lqr_gains(period, *yaw)
    gains = (xy, xy, z)
    rates = [feed + e*k_angle/k_rate for feed, e, (k_angle, k_rate)
             in zip(reference_rate, rotation_vector(error), gains)]
    # Keep fast, large turns within the gyro's range; locally this is the unmodified LQR law.
    factor = max(1.0, math.hypot(*rates)/max_rate)
    return [inertia*k_rate*(desired/factor - measured)
            for inertia, (_, k_rate), desired, measured in zip((INERTIA_XY, INERTIA_XY, INERTIA_Z),
                                                              gains, rates, omega)]


class Stand:
    def __init__(self, values):
        self.imu = int(values["imu"])
        self.max_rate = MAX_RATE  # the fastest turn asked: two thirds of the IMU's gyro range (start() reads its spec)
        self.thrusts = [int(values[f"thrust_{i}"]) for i in range(1, 5)]
        self.moments = [int(values[f"moment_{i}"]) for i in range(1, 5)]
        self.target = from_rpy(*(float(values[k]) for k in ("roll", "pitch", "yaw")))
        self.manual_target = self.target
        self.goal = int(values.get("goal") or 0)
        self.feedback = values.get("feedback", "PD")
        self.start_inverse = (1.0, 0.0, 0.0, 0.0)
        self.goal_due = 0.0
        self.goal_elapsed = 0.0
        self.goal_rate = (0., 0., 0.)  # the handle's angular velocity in the startup frame
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.world_acceleration = (0.0, 0.0, 0.0)
        self.bias_g = [0.0] * 3
        self.bias_a = [0.0] * 3
        self.calibrated_s = 0.0
        self.last_sample = -1
        self.report_s = 0.0
        self.guidance = None
        self.rotors = []
        self.shaft_rates = [0.] * 4
        self.flight_mass = MASS
        self.body_mass = MASS
        self.owner = 0
        self.lower_thrust, self.upper_thrust = 0., MAX_THRUST
        self.drag_ratio = MOMENT_PER_NEWTON
        self.thrust_labels = values.get("thrust_labels", True) not in (False, 0, "0", "false", "False")

    def bind_rotors(self, rotors):
        if not any(force in rotors for force in self.thrusts):
            return
        for force, drag in zip(self.thrusts, self.moments):
            if force not in rotors or int(rotors[force][1]["drag"]) != drag:
                raise ValueError("Нужны четыре винта с тягами и моментами этого корпуса")
            blade, fields = rotors[force]
            self.rotors.append((blade, int(fields["shaft"])))
        self.lower_thrust = ROTOR_K * MIN_ROTOR_RATE**2
        self.upper_thrust = ROTOR_K * MAX_ROTOR_RATE**2
        self.drag_ratio = ROTOR_B / ROTOR_K

    def read_shafts(self, body, bodies):
        if not self.rotors:
            return
        # Project relative angular velocity onto the rotor shaft, along chassis +Y.
        rx, ry, rz = map(math.radians, body["rotation"])
        sx, sy, sz = map(math.sin, (rx, ry, rz))
        cx, cy, cz = map(math.cos, (rx, ry, rz))
        up = (sy*sx*cz-cy*sz, cx*cz, cy*sx*cz+sy*sz)
        rates = []
        self.body_mass = mass = body["mass"]
        for blade, shaft in self.rotors:
            rotor = bodies[blade]
            mass += rotor["mass"]
            rates.append(sum((a-b)*n for a,b,n in zip(rotor["angular_velocity"], body["angular_velocity"], up)))
        self.shaft_rates, self.flight_mass = rates, mass

    def bind_goal(self, scene, owner):
        if self.goal:
            try:
                lines = scene.ed.scene_get(id=self.goal)["lines"]
                if ["goal", "effector", owner] not in lines:
                    self.goal = 0
                    return
                self.start_inverse = conjugate(editor_turn(shape_field(scene, owner, "rotation")))
                self.update_goal(scene, 0.0)
            except OperationError:
                self.goal = 0

    def update_goal(self, scene, dt):
        if not self.goal:
            return
        self.goal_elapsed += dt
        self.goal_due -= dt
        if self.goal_due > 1e-8:
            return
        self.goal_due = 1.0 / 30.0
        elapsed, self.goal_elapsed = self.goal_elapsed, 0.0
        try:
            # This is the operator's authored handle, never the simulated body's attitude.
            target = editor_turn(shape_field(scene, self.goal, "rotation"))
            self.track_goal(mul(self.start_inverse, target), elapsed)
        except OperationError:
            self.goal = 0
            self.target = self.manual_target
            self.goal_rate = (0., 0., 0.)

    def track_goal(self, target, elapsed):
        # Difference in a fixed frame so rotations about changing gizmo axes can be combined.
        increment = rotation_vector(mul(target, conjugate(self.target)))
        self.target = target
        if elapsed <= 0 or math.hypot(*increment) > 1.5*self.max_rate*elapsed:
            # A pasted pose or a discontinuous jump sets an angle with no requested spin.
            self.goal_rate = (0., 0., 0.)
            return
        blend = -math.expm1(-elapsed/0.045)
        self.goal_rate = tuple(previous + blend*(delta/elapsed - previous)
                               for previous, delta in zip(self.goal_rate, increment))

    def commands(self, thrusts):
        result = {}
        if self.rotors:
            for i, (_, shaft) in enumerate(self.rotors):
                sign = CORNERS[i][2]
                requested = max(self.lower_thrust, min(self.upper_thrust, thrusts[i]))
                result[shaft] = {"velocity": -sign * math.sqrt(requested / ROTOR_K)}
                actual = self.shaft_rates[i]
                result[self.thrusts[i]] = {"strength": ROTOR_K * actual**2}
                # Drag acts on the blade. The native motor transfers the reaction to the frame.
                result[self.moments[i]] = {"strength": -ROTOR_B * actual * abs(actual)}
            return result
        for newtons, force, torque, (_, _, sign) in zip(thrusts, self.thrusts, self.moments, CORNERS):
            result[force] = {"strength": newtons}
            result[torque] = {"strength": sign * MOMENT_PER_NEWTON * newtons}
        return result

    def step(self, dt, sensor):
        stamp = sensor.get("sample_ns", -1)
        starting_thrust = self.flight_mass * GRAVITY / 4 if self.guidance else 0.0
        if stamp <= 0 or sensor.get("problem") or not sensor.get("gyro"):
            return self.commands([starting_thrust] * 4)
        if stamp == self.last_sample:
            return {}
        elapsed = (stamp - self.last_sample) / 1e9 if self.last_sample >= 0 else dt
        self.last_sample = stamp
        accel, gyro = sensor["accel"], sensor["gyro"]
        if self.calibrated_s < CALIBRATION_S:
            self.calibrated_s += elapsed
            weight = elapsed / self.calibrated_s
            for i in range(3):
                self.bias_g[i] += weight * (gyro[i] - self.bias_g[i])
                expected = GRAVITY if i == 2 else 0.0
                self.bias_a[i] += weight * (accel[i] - expected - self.bias_a[i])
            if self.guidance and self.guidance.start_heading is not None:
                self.q = from_rpy(0, 0, math.degrees(self.guidance.start_heading))
            return self.commands([starting_thrust] * 4)

        omega = [g-b for g, b in zip(gyro, self.bias_g)]
        specific = [a-b for a, b in zip(accel, self.bias_a)]
        rate = list(omega)
        if 0.8 * GRAVITY < math.hypot(*specific) < 1.2 * GRAVITY:
            # In free flight the accelerometer senses thrust as well as the effect of gravity.
            up = self.guidance.specific_direction if self.guidance else (0., 0., 1.)
            predicted_up = mul(mul(conjugate(self.q), (0, *up)), self.q)[1:]
            tilt_error = cross(unit(specific), predicted_up)
            rate = [w + 1.2 * e for w, e in zip(omega, tilt_error)]
        speed = math.hypot(*rate)
        if speed > 1e-10:
            half_angle = 0.5 * speed * elapsed
            dq = (math.cos(half_angle), *(w * math.sin(half_angle) / speed for w in rate))
            self.q = unit(mul(self.q, dq))
        # The specific force in the level frame (forward, left, up of the start, as the editor's x, -z, y), gravity
        # taken out: the frame's acceleration in editor axes, for the guidance's place between fixes.
        f = mul(mul(self.q, (0, *specific)), conjugate(self.q))[1:]
        self.world_acceleration = (f[0], f[2] - GRAVITY, -f[1])

        error = mul(conjugate(self.q), self.target)
        tx, ty, tz = self.moment(error, omega, dt)
        if self.guidance:
            # Preserve collective and tilt authority. Each rotor bounds the same signed yaw increment.
            collective = self.guidance.collective
            tilt = [(-z*tx - x*ty)/(4*ARM) for x,z,_ in CORNERS]
            scale = max(1., max(tilt)/(self.upper_thrust-collective), -min(tilt)/(collective-self.lower_thrust))
            base = [collective + d/scale for d in tilt]
            low, high = -self.upper_thrust, self.upper_thrust
            for force, (_, _, spin) in zip(base, CORNERS):
                lo, hi = (self.lower_thrust-force, self.upper_thrust-force) if spin>0 else (force-self.upper_thrust, force-self.lower_thrust)
                low, high = max(low,lo), min(high,hi)
            yaw_delta = max(low, min(high, tz/(4*self.drag_ratio)))
            return self.commands([f + spin*yaw_delta for f,(_,_,spin) in zip(base,CORNERS)])
        delta = [(-z * tx - x * ty) / (4 * ARM) + spin * tz / (4 * self.drag_ratio)
                 for x, z, spin in CORNERS]
        # Scale differential thrust as a group to preserve the commanded moment direction.
        limit = max(1.0, max(delta) / (MAX_THRUST - TRIM), -min(delta) / TRIM)
        return self.commands([TRIM + d / limit for d in delta])

    def moment(self, error, omega, dt):
        if self.feedback == "LQR":
            rate_body = mul(mul(conjugate(self.q), (0, *self.goal_rate)), self.q)[1:]
            return lqr_moment(error, omega, dt, LQR_TILT, LQR_YAW, max_rate=self.max_rate, reference_rate=rate_body)
        direction = 1 if error[0] >= 0 else -1
        return [inertia * (wn**2 * 2 * direction * e - 2 * 0.95 * wn * w)
                for inertia, wn, e, w in zip((INERTIA_XY, INERTIA_XY, INERTIA_Z),
                                             (4.5, 4.5, 3.5), error[1:], omega)]

    def readings(self):
        roll, pitch, yaw = to_rpy(self.q)
        error = mul(conjugate(self.q), self.target)
        angle = math.degrees(2 * math.atan2(math.hypot(*error[1:]), abs(error[0])))
        return dict(phase="Калибровка нуля" if self.calibrated_s < CALIBRATION_S else "Удержание",
                    rotor_rpm="  ".join(f"{w*30/math.pi:+.0f}" for w in self.shaft_rates) if self.rotors else "—",
                    source="Центр и курс куба" if self.guidance else ("Поворот куба" if self.goal else "Углы в компоненте"),
                    yaw_ref=round(math.degrees(self.guidance.heading), 1) if self.guidance else round(to_rpy(self.target)[2],1),
                    distance=round(self.guidance.distance, 3) if self.guidance else "—",
                    avoidance=self.guidance.navigator.state if self.guidance and self.guidance.navigator else "Без лидара",
                    roll=round(roll, 2), pitch=round(pitch, 2), yaw=round(yaw, 2),
                    q=" ".join(f"{a:+.4f}" for a in self.q), error_deg=round(angle, 2))


class AxisKalman:
    """Where the frame is along one axis and how fast, from two imperfect witnesses - PX4's EKF2 in one dimension.
    The accelerometer (every frame, smooth, its error growing as it is summed) carries the place on between fixes; each GNSS
    fix (7 Hz, right on average, each one off by its noise) pulls the estimate towards itself by the share its noise earns
    against the drift the accelerometer has gathered since. The shares are not tuned: they are the two datasheets' numbers.
    State p, v; covariance P = [[pp, pv], [pv, vv]]."""

    def __init__(self, p, v, sigma_p, sigma_v):
        self.p, self.v = p, v
        self.pp, self.pv, self.vv = sigma_p * sigma_p, 0.0, sigma_v * sigma_v

    def predict(self, a, dt, sigma_a):
        """p += v dt + a dt²/2, v += a dt; P = F P Fᵀ + Q, Q the white acceleration noise sigma_a over dt."""
        self.p += self.v * dt + 0.5 * a * dt * dt
        self.v += a * dt
        q = sigma_a * sigma_a
        pp = self.pp + 2 * dt * self.pv + dt * dt * self.vv + q * dt ** 4 / 4
        pv = self.pv + dt * self.vv + q * dt ** 3 / 2
        self.pp, self.pv, self.vv = pp, pv, self.vv + q * dt * dt

    def correct(self, z, sigma, of_place):
        """One measurement - the place (of_place) or the velocity - with its noise sigma: the gain is the estimate's
        variance against the sum of it and the measurement's, so a noisier witness moves the estimate less."""
        h_p, h_v = (1.0, 0.0) if of_place else (0.0, 1.0)
        s = (self.pp if of_place else self.vv) + sigma * sigma
        k_p, k_v = (self.pp / s, self.pv / s) if of_place else (self.pv / s, self.vv / s)
        r = z - (self.p if of_place else self.v)
        self.p += k_p * r
        self.v += k_v * r
        hp_p, hp_v = (self.pp, self.pv) if of_place else (self.pv, self.vv)  # H P: the row the measurement reads
        self.pp -= k_p * hp_p
        self.pv -= k_p * hp_v
        self.vv -= k_v * hp_v


class Guidance:
    """Position and velocity feedback in editor axes (Y up) with independent heading control."""

    def __init__(self, owner, values):
        self.owner, self.goal = owner, int(values["goal"])
        self.max_slope = math.tan(math.radians(max(1., min(30., float(values.get("tilt_limit", 5.))))))
        self.target = None
        self.heading = 0.
        self.cube_heading = None  # the cube's own heading last read: a change is the person turning it
        self.gnss = int(values.get("gnss") or 0)
        self.lidar = int(values.get("lidar") or 0)
        self.navigator = None  # voxel_map.Navigator when a lidar is given (start() reads its spec)
        self.trail = []        # where the frame flew by its own estimate, drawn orange as the car's odometry
        self.path = None       # the cube's path through its waypoints (start() reads them), drawn once green
        self.start_heading = None  # the frame's heading as it was placed: the IMU's yaw starts from it
        self.fix_ns = -1
        self.lever = (0., 0., 0.)  # the antenna from the centre of mass, in the frame's axes (PX4's EKF2_GPS_POS_*)
        self.next_read = 0.
        self.position = self.velocity = None
        self.filters = None  # an AxisKalman an axis, made at the first fix
        self.fix_velocity = None
        # The witnesses' noise, from the datasheets (start() reads the frame's own GNSS spec): the place 1.1 cm (RTK), the
        # velocity's 0.05 m/s median as a sigma (/0.6745), the accelerometer 400 ug/sqrt(Hz) over 260 Hz with half a degree
        # of attitude error tilting gravity into it - 0.1 m/s².
        self.sigma_place, self.sigma_height, self.sigma_velocity, self.sigma_accel = .011, .011, .05 / .6745, .1
        self.acceleration = (0., 0., 0.)
        self.specific_direction = (0., 0., 1.)
        self.integral = [0., 0., 0.]
        self.collective, self.distance = TRIM, 0.
        # The path's own velocity and acceleration, fed forward (a = a* + Kp e + Kv (v* - v)): without them the frame
        # trails a moving cube by Kv v*/Kp (13 cm at 0.18 m/s) and swings wide of every turn.
        self.previous_target, self.reference_velocity, self.reference_acceleration = None, (0., 0., 0.), (0., 0., 0.)

    def receive(self, fix, dt, acceleration=(0., 0., 0.)):
        """The GNSS reading of this frame and the accelerometer's world acceleration (editor axes, gravity taken out):
        every frame the place is carried on by the acceleration, each new fix corrects it (AxisKalman) - the controller
        never sees where the frame truly is, and a fix's centimetre of noise is no longer a step it chases 7 times a second."""
        if self.filters is not None:
            for f, a in zip(self.filters, acceleration):
                f.predict(a, dt, self.sigma_accel)
        stamp = fix.get("sample_ns", -1)
        if fix.get("position") is not None and stamp > 0 and stamp != self.fix_ns:
            elapsed = (stamp - self.fix_ns) / 1e9 if self.fix_ns > 0 else dt
            # The fix is the antenna's place; the centre of mass is the lever below it. The lever stands nearly upright and
            # the frame tilts at most tilt_limit, so it is taken unturned: 5° moves a 2 cm lever 2 mm.
            centre = tuple(a - l for a, l in zip(fix["position"], self.lever))
            self.fix_ns = stamp
            sigmas = (self.sigma_place, self.sigma_height, self.sigma_place)
            if self.filters is None:
                self.filters = [AxisKalman(p, v, sp, self.sigma_velocity) for p, v, sp in zip(centre, fix["velocity"], sigmas)]
            else:
                for f, p, v, sp in zip(self.filters, centre, fix["velocity"], sigmas):
                    f.correct(p, sp, True)
                    f.correct(v, self.sigma_velocity, False)
            # The tilt reference from the filter's velocity, not the fix's: a fix's velocity is white noise (5 cm/s at
            # 7 Hz), differenced it is 0.7 m/s² - a 4° false tilt the frame flew; held still, 8-10 cm of wander -> 3-4 cm.
            self.observe(tuple(f.v for f in self.filters), elapsed)
        if self.filters is not None:
            self.position = tuple(f.p for f in self.filters)
            self.velocity = tuple(f.v for f in self.filters)

    def observe(self, velocity, dt):
        """The fixes' own velocity, differenced: the frame's acceleration the attitude filter takes gravity's way from."""
        if self.fix_velocity is not None and dt > 0:
            blend = -math.expm1(-dt/.07)
            self.acceleration = tuple(a + blend*((v-old)/dt - a)
                                      for a,v,old in zip(self.acceleration,velocity,self.fix_velocity))
        self.fix_velocity = velocity
        x,y,z = self.acceleration
        proper = (x, -z, GRAVITY + y)  # editor X,Y,Z -> IMU forward,left,up
        if math.hypot(*proper) > .3*GRAVITY:
            self.specific_direction = unit(proper)

    def update(self, scene, stand, dt):
        reference = path_setpoint(self.goal) if self.goal else None
        self.next_read -= dt
        if reference is not None:
            self.target = reference["position"]
            if self.previous_target is not None and dt > 0:
                blend = -math.expm1(-dt/.05)
                velocity = tuple((t-old)/dt for t,old in zip(self.target,self.previous_target))
                self.reference_acceleration = tuple(a + blend*((v-old)/dt - a) for a,v,old in
                                                    zip(self.reference_acceleration,velocity,self.reference_velocity))
                self.reference_velocity = tuple(old + blend*(v-old) for old,v in zip(self.reference_velocity,velocity))
            self.previous_target = self.target
            requested = heading(editor_turn(reference["rotation"]))
            if requested is not None:
                self.heading = requested
            self.next_read = 0.0
        else:  # a cube moved by hand: a point to hold, no path to lead
            self.previous_target, self.reference_velocity, self.reference_acceleration = None, (0., 0., 0.), (0., 0., 0.)
        if reference is None and self.goal and self.next_read <= 1e-8:
            self.next_read = 1/30
            try:
                # Read both authored fields in one request while the person moves or turns the handle.
                lines = scene.ed.scene_get(id=self.goal)["lines"]
                shape = next(line for line in lines if line[0] == "shape")
                p, r = shape.index("position") + 1, shape.index("rotation") + 1
                self.target = shape[p:p+3]
                requested = heading(editor_turn(shape[r:r+3]))
                if requested is not None and requested != self.cube_heading:  # the person turned the cube: its heading
                    self.heading = self.cube_heading = requested
            except (OperationError, StopIteration, ValueError):
                if self.goal:
                    self.target, self.goal = self.position, 0  # hold where the handle disappeared
        if self.position is None or self.target is None:
            return
        target = self.target
        if self.navigator:  # something between the frame and the cube: chase the carrot round it, its own speed fed forward by nothing
            target, detour = self.navigator.steer(self.position, self.target, dt)
            if detour:
                self.reference_velocity, self.reference_acceleration = (0., 0., 0.), (0., 0., 0.)
        error = [ref-p for ref,p in zip(target,self.position)]
        self.distance = math.dist(self.target, self.position)
        # A cube moved by hand and far off: the nose turns to it, as a drone's «fly to a point» does - the camera in the nose
        # looks where it goes. Within 25 cm the heading stays: so close, each centimetre of the estimate would swing it.
        if (reference is None or target is not self.target) and math.hypot(error[0], error[2]) > .25:
            self.heading = math.atan2(-error[2], error[0])  # forward x, left -z (the IMU's axes, as heading() reads them)
        if stand.calibrated_s < CALIBRATION_S:
            return
        # a = a* + Kp (p* - p) + Kv (v* - v). Integrate only near the target to trim a steady tilt bias.
        for i, e in enumerate(error):
            if abs(e) < .07 and abs(self.velocity[i]) < .065:
                self.integral[i] = max(-.12, min(.12, self.integral[i] + .85*e*dt))
        ax,ay,az = [a_ref+kp*e+kv*(v_ref-v)+trim for kp,kv,e,v,trim,v_ref,a_ref in
                    zip((5.5,7.,5.5),(4.,4.3,4.),error,self.velocity,self.integral,
                        self.reference_velocity,self.reference_acceleration)]
        up = GRAVITY + max(-3.5, min(4., ay))
        scale = max(1., math.hypot(ax,az)/(up*self.max_slope))
        ax,az = ax/scale,az/scale
        # Express the same world thrust in axes turned to the commanded heading.
        c, s = math.cos(self.heading), math.sin(self.heading)
        forward = c*ax - s*az
        left = -s*ax - c*az
        roll = math.degrees(math.atan2(-left, math.hypot(forward,up)))
        pitch = math.degrees(math.atan2(forward,up))
        stand.track_goal(from_rpy(roll,pitch,math.degrees(self.heading)),dt)
        self.collective = max(stand.lower_thrust + .12, min(.88*stand.upper_thrust,
                              stand.flight_mass*math.hypot(ax, up, az)/4))


active = []


# The corners the mixer expects, in the frame's own axes (x forward, z right): the order goes round - a retelling agent
# found it only by twenty runs, and a box laid out otherwise flips at its first second.
CORNER_NAMES = ((-1, -1, "сзади слева"), (1, -1, "спереди слева"), (1, 1, "спереди справа"), (-1, 1, "сзади справа"))  # CORNERS: their spins


def layout_faults(scene, owner, values):
    """What of this frame's layout the mixer cannot fly, in words: a thrust off its corner, an IMU not turned z-up. A
    moment's place does not matter (X500 hangs them on the blades), only its number: the way it turns."""
    faults = []
    for i, (sx, sz, corner) in enumerate(CORNER_NAMES, start=1):
        ident = int(values.get(f"thrust_{i}") or 0)
        if scene.ed.scene_get(id=ident, line="object", key="parent", count=1)["values"][0] != owner:
            faults.append(f"тяга {i} не на корпусе")
            continue
        x, _, z = scene.ed.scene_get(id=ident, line="pose", key="position", count=3)["values"]
        if x * sx <= 0 or z * sz <= 0:
            faults.append(f"тяга {i} стоит не {corner} (x {x:+.2f}, z {z:+.2f} м)")
    turn = scene.ed.scene_get(id=int(values.get("imu") or 0), line="pose", key="rotation", count=3)["values"]
    if any(abs(a - b) > 1 for a, b in zip(turn, (-90, 0, 0))):
        faults.append(f"IMU повёрнут {turn[0]:g} {turn[1]:g} {turn[2]:g}, нужен -90 0 0 (его z вверх)")
    return faults


@on_play
def start(scene):
    active.clear()
    guidance = dict(PositionHold.instances(scene))
    rotors = {int(v["thrust"]): (owner, v) for owner, v in Rotor.instances(scene)}
    for owner, values in AttitudeHold.instances(scene):
        links = ["imu"] + [f"{kind}_{i}" for kind in ("thrust", "moment") for i in range(1, 5)]
        ids = [int(values[k] or 0) for k in links]
        if all(ids) and len(set(ids)) == len(ids):
            for fault in layout_faults(scene, owner, values):
                print(f"«Ориентация по IMU» на {owner}: {fault}")
            stand = Stand(values)
            stand.owner = owner
            stand.bind_rotors(rotors)
            try:  # the turn's limit from this IMU's own datasheet: two thirds of its gyro's range, the rest a margin before it saturates
                stand.max_rate = math.radians(scene.ed.scene_get(id=stand.imu, line="spec", key="gyro_range_dps", count=1)["values"][0]) * 2 / 3
            except (OperationError, IndexError, KeyError, TypeError):
                pass
            if owner in guidance and guidance[owner].get("goal"):
                stand.guidance = Guidance(owner,guidance[owner])
                stand.guidance.start_heading = heading(editor_turn(shape_field(scene, owner, "rotation")))
                if stand.guidance.gnss:
                    antenna = scene.ed.scene_get(id=stand.guidance.gnss, line="pose", key="position", count=3)["values"]
                    centre = scene.ed.scene_get(id=owner, line="rigid", key="center_of_mass", count=3)["values"]
                    stand.guidance.lever = tuple(a - c for a, c in zip(antenna, centre))
                    try:  # the filter's trust in the fixes: this receiver's own datasheet, not a number in the code
                        spec = lambda key: scene.ed.scene_get(id=stand.guidance.gnss, line="spec", key=key, count=1)["values"][0]
                        g = stand.guidance
                        g.sigma_place, g.sigma_height, g.sigma_velocity = spec("h_acc_m"), spec("v_acc_m"), spec("vel_acc_m_s") / .6745
                    except (OperationError, IndexError, KeyError, TypeError):
                        pass  # a spec without them: the RTK receiver's numbers stay
                    if stand.guidance.lidar:
                        stand.guidance.navigator = navigator_for(scene, owner, stand.guidance.lidar)
                    stand.guidance.path = goal_path(scene, stand.guidance.goal)
                else:
                    print(f"«Полёт к точке» на {owner}: нет GNSS - координатам неоткуда взяться: корпус держит только ориентацию, и его сносит")
            else:
                stand.bind_goal(scene, owner)
            active.append(stand)
    if active:
        if any(stand.goal or stand.guidance for stand in active):
            mark_front(scene)
        show(**active[0].readings())


def goal_path(scene, goal):
    """The cube's path as its waypoints draw it (closed when it loops); None when it has none."""
    try:
        lines = scene.ed.scene_get(id=goal)["lines"]
    except OperationError:
        return None
    points = [tuple(float(v) for v in line[1:4]) for line in lines if line[0] == "waypoint"]
    loops = any(line[0] == "path" and "loop" in line and line[line.index("loop") + 1] in (1, "1") for line in lines)
    return points + points[:1] if len(points) > 1 and loops else points if len(points) > 1 else None


def navigator_for(scene, owner, lidar):
    """The obstacle map of this frame's lidar: its rays from its spec, its place from the centre of mass in the IMU's axes."""
    get = lambda ident, line, key, count: scene.ed.scene_get(id=ident, line=line, key=key, count=count)["values"]
    turn = get(lidar, "pose", "rotation", 3)
    if any(abs(a - b) > 1 for a, b in zip(turn, (-90, 0, 0))):
        print(f"«Полёт к точке» на {owner}: лидар повёрнут {turn[0]:g} {turn[1]:g} {turn[2]:g}, нужен -90 0 0 (его z вверх) - без облёта")
        return None
    spec = {key: get(lidar, "spec", key, 1)[0] for key in ("rays_h", "fov_h_deg", "rays_v", "fov_v_deg")}
    x, y, z = (a - c for a, c in zip(get(lidar, "pose", "position", 3), get(owner, "rigid", "center_of_mass", 3)))
    return Navigator(lidar, spec, (x, -z, y))


@on_tick(world=True)
def rotor_air(scene, dt, bodies):
    # The air of the rotors - physics, not the controller's view: each blade's thrust and drag from its true spin.
    for stand in active:
        body = bodies.get(stand.owner)
        if body is not None:
            stand.read_shafts(body, bodies)


@on_tick
def control(scene, dt, sensors):
    commands = {}
    for index, stand in enumerate(active):
        if stand.guidance:
            stand.guidance.receive(sensors.get(stand.guidance.gnss, {}), dt, stand.world_acceleration)
            nav = stand.guidance.navigator
            if nav and nav.observe(sensors.get(nav.lidar, {}), stand.guidance.position, stand.q):
                draw.points(f"quad/map/{stand.owner}", [voxel_centre(v) for v in nav.map.obstacles], colour="#ff5d5d", size=4)
            stand.guidance.update(scene, stand, dt)
        else:
            stand.update_goal(scene, dt)
        applied = stand.step(dt, sensors.get(stand.imu, {}))
        commands.update(applied)
        stand.report_s += dt
        if stand.report_s >= 0.1:
            if index == 0:
                show(**stand.readings())
            if stand.rotors and stand.thrust_labels:
                for number, force in enumerate(stand.thrusts, 1):
                    if force not in applied:
                        continue
                    newtons = applied[force]["strength"]
                    # Native constant-force marks use 10 N per kg of their owning body per metre.
                    height = newtons / (10 * stand.body_mass)
                    # a quiet number at each thrust's tip, not a card: the drone is the picture, its forces its footnotes
                    draw.label(f"quad/thrust/{force}", (0, height + 0.004, 0), f"{number} · {newtons:.2f} Н",
                               object=force, space="world", size=8, colour="#d6cdf7", opacity=0.75)
            g = stand.guidance
            if g and g.position is not None and stand.calibrated_s >= CALIBRATION_S:
                if g.path:  # drawn once a run: a drawing's key holds it till Stop
                    draw.line(f"quad/path/{stand.owner}", g.path, colour="#7fe3a0")
                    g.path = []
                if not g.trail or math.dist(g.trail[-1], g.position) > 0.02:
                    g.trail.append(tuple(g.position))
                    draw.line(f"quad/trail/{stand.owner}", g.trail[-2000:], colour="#ffac49")
            nav = stand.guidance.navigator if stand.guidance else None
            if nav:
                if nav.path and nav.carrot is not None:
                    draw.line(f"quad/plan/{stand.owner}", nav.path, colour="#5ec8ff")
                else:
                    draw.clear(f"quad/plan/{stand.owner}")
            stand.report_s = 0.0
    return commands
