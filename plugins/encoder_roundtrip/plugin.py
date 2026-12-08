"""Run an encoder-controlled driving or turning maneuver from Play."""
import math
from dataclasses import dataclass

from kinetica.plugin import component, draw, field, on_change, on_play, on_stop, on_tick

from encoder_control import CONTROL_LIMIT, FRAMES_PER_UPDATE, Leg, SETTLE_FRAMES, TURN_FRAMES
from heading_control import MAX_DUTY, HeadingControl, HeadingTurnController, clear_heading, draw_heading, draw_readout, limit
from odometry import wheel_scales
from route_control import RouteControl, RouteController, clear_route, route_points, show_route
from straight_control import StraightControl, StraightPositionController, clear_straight, draw_straight, reference_from


@component(label="Контроллер заезда", help="На «Пуске» едет или поворачивает по отсчётам колёсных энкодеров.")
class RoundTripController:
    pivot = field(False, label="Разворот на месте")
    counts = field(10000, range=(100, 20000), label="Отсчётов в одну сторону")
    right_front = field(0, ref="joint", label="Правый передний шарнир")
    right_rear = field(0, ref="joint", label="Правый задний шарнир")
    left_front = field(0, ref="joint", label="Левый передний шарнир")
    left_rear = field(0, ref="joint", label="Левый задний шарнир")


SIDES = ("right_front", "right_rear", "left_front", "left_rear")
DIRECTIONS = (-1, -1, 1, 1)
ZERO = (0.0,) * 4
run = None


def find_wiring(editor, params):
    joints = tuple(params[side] for side in SIDES)
    objects = editor.scene_list()["objects"]
    encoders, drivers = {}, {}
    for row in objects:
        if row["kind"] == "sensor":
            sensor = editor.scene_get(id=row["id"])
            line = next((line for line in sensor["lines"] if line[0] == "encoder"), None)
            if line and line[line.index("dof") + 1] == "rx":
                obj = next(line for line in sensor["lines"] if line[0] == "object")
                if "parent" in obj:
                    encoders[obj[obj.index("parent") + 1]] = row["id"]
        elif row["kind"] == "driver":
            bridge = next(line for line in editor.scene_get(id=row["id"])["lines"] if line[0] == "bridge")
            if bridge[bridge.index("dof") + 1] == "rx":
                drivers[bridge[bridge.index("joint") + 1]] = row["id"]
    if len(set(joints)) != 4 or any(j not in encoders or j not in drivers for j in joints):
        raise ValueError("Нужны четыре разных шарнира с энкодером и драйвером на rx.")
    return tuple((encoders[j], drivers[j], sign) for j, sign in zip(joints, DIRECTIONS))


@dataclass
class Run:
    wiring: tuple
    distance: int
    pivot: bool
    phase: str = "settling"
    wait_frames: int = SETTLE_FRAMES
    elapsed: float = 0.0
    leg: object = None
    origin: tuple = ()
    heading: object = None
    mean_count_at_start: object = None
    last_mean_count: object = None
    straight: object = None
    route: object = None

    def commands(self, duties):
        return {driver: {"duty": sign * duty}
                for (_, driver, sign), duty in zip(self.wiring, duties)}


def status(message):
    title = "Разворот на месте" if run.pivot else "Заезд A–Б–A"
    draw.label("encoder_roundtrip_status", (0, 0, 0), message, title=title,
               space="screen", place=(0.02, 0.86), background=(0.08, 0.12, 0.16, 0.93),
               stroke=(0.40, 0.74, 0.98))


def chassis_imu(editor, chassis, params):
    sensor = int(params["imu"])
    lines = editor.scene_get(id=sensor).get("lines", [])
    body = next((line for line in lines if line[0] == "object"), [])
    attached = "parent" in body and body[body.index("parent") + 1] == chassis
    if not attached or not any(line[0] == "imu" for line in lines):
        raise ValueError("Выберите IMU, установленную на шасси.")
    return sensor


@on_play
def start(scene):
    global run
    run = None
    active = RoundTripController.instances(scene)
    heading = HeadingTurnController.instances(scene)
    straight = StraightPositionController.instances(scene)
    route = RouteController.instances(scene)
    controllers = active + heading + straight + route
    if not controllers:
        return
    if len(controllers) != 1:
        print("Движение: выберите один контроллер для машинки.")
        return
    chassis, params = controllers[0]
    editor = scene.ed
    body = editor.scene_get(id=chassis)
    if body["kind"] != "entity":
        print("Заезд: компонент должен стоять на шасси.")
        return
    try:
        wiring = find_wiring(editor, params)
        if route:
            sensor = chassis_imu(editor, chassis, params)
            scales = wheel_scales(editor, [int(params[side]) for side in SIDES], wiring)
            control = RouteControl(chassis, sensor, params, scales, reference_from(body["lines"]))
            run = Run(wiring, 0, False, route=control)
            show_route(control.reference, control.points, control)
            return
        if straight:
            sensor = chassis_imu(editor, chassis, params)
            scales = wheel_scales(editor, [int(params[side]) for side in SIDES], wiring)
            straight_run = StraightControl(chassis, sensor, params, scales, reference_from(body["lines"]))
            run = Run(wiring, 0, False, straight=straight_run)
            draw_straight(straight_run.reference, straight_run.target, phase="Калибровка нуля")
            return
        if heading:
            sensor = chassis_imu(editor, chassis, params)
            angle = float(params["angle"])
            if not -180.0 <= angle <= 180.0:
                raise ValueError("Угол должен быть от −180° до +180°.")
            tuning = tuple(float(params[key]) for key in ("angle_kp", "rate_kp", "rate_ki", "rate_kd")) if params["pid"] else None
            run = Run(wiring, 0, True, heading=HeadingControl(chassis, sensor, angle, tuning))
            draw_heading(chassis, sensor, run.heading.target)
            draw_readout(run.heading.target, 0.0, 0.0, "Калибровка нуля · машинка неподвижна")
            return
        distance = int(params["counts"])
        if not 100 <= distance <= 20000:
            raise ValueError("Отсчётов на участок должно быть от 100 до 20 000.")
    except (KeyError, ValueError, StopIteration) as error:
        print("Заезд: " + str(error))
        return
    run = Run(wiring, distance, bool(params["pivot"]))


def steer_by_imu(control, dt, sensors):
    before = control.phase
    duty = control.step(sensors.get(control.sensor), dt)
    control.report_time += dt
    if before != control.phase or (control.report_time >= 0.12 and control.phase != "fault"):
        control.report_time = 0.0
        phase = {
            "calibrating": "Калибровка нуля · машинка неподвижна",
            "turning": "Поворот · голубой курс, янтарная цель",
            "done": "Угол достигнут · моторы остановлены",
            "fault": control.error_message,
        }[control.phase]
        draw_heading(control.chassis, control.sensor, control.target, control.yaw)
        draw_readout(control.target, control.yaw, control.rate, phase)
        if before != control.phase and control.phase in ("done", "fault"):
            print(f"IMU: {phase}; цель {math.degrees(control.target):+.2f}°, курс {math.degrees(control.yaw):+.2f}°.", flush=True)
    if control.phase != "turning":
        return run.commands(ZERO)

    # Equal and opposite travel should keep the centre still. Correct the
    # mean signed wheel travel while the IMU independently controls heading.
    readings = [sensors.get(encoder, {}).get("count") for encoder, _, _ in run.wiring]
    correction = 0.0
    if all(isinstance(count, int) for count in readings):
        mean = sum(sign * count for count, (_, _, sign) in zip(readings, run.wiring)) / 4
        if run.mean_count_at_start is None:
            run.mean_count_at_start = run.last_mean_count = mean
        error = mean - run.mean_count_at_start
        speed = (mean - run.last_mean_count) / dt
        run.last_mean_count = mean
        balance_weight = min(1.0, abs(control.target - control.yaw) / math.radians(3.0))
        margin = MAX_DUTY - abs(duty) if control.pid else 0.11
        correction = balance_weight * limit(-0.00038 * error - 0.000035 * speed, min(margin, 0.11, abs(duty) * 0.6))

    return run.commands(tuple(limit(command + correction, MAX_DUTY) for command in (-duty, -duty, duty, duty)))


@on_change
def preview_heading(scene):
    if run is not None:
        return
    active = HeadingTurnController.instances(scene)
    straight = StraightPositionController.instances(scene)
    route = RouteController.instances(scene)
    if len(route) == 1:
        chassis, params = route[0]
        try:
            show_route(reference_from(scene.ed.scene_get(id=chassis)["lines"]), route_points(params))
        except (ValueError, StopIteration):
            clear_route()
    else:
        clear_route()
    if len(straight) == 1:
        chassis, params = straight[0]
        pose = reference_from(scene.ed.scene_get(id=chassis)["lines"])
        draw_straight(pose, float(params["distance"]))
    else:
        clear_straight()
    if len(active) != 1:
        clear_heading()
        return
    chassis, params = active[0]
    sensor = int(params["imu"])
    angle = float(params["angle"])
    if not sensor or not -180.0 <= angle <= 180.0:
        clear_heading()
        return
    target = math.radians(angle)
    draw_heading(chassis, sensor, target)
    draw_readout(target, 0.0, 0.0, "Исходное положение · калибровка по Play")


@on_tick
def drive(scene, dt, sensors):
    if run is None:
        return {}
    if run.phase in ("done", "fault"):
        return run.commands(ZERO)
    if run.wait_frames:
        run.wait_frames -= 1
        return run.commands(ZERO)
    if run.heading is not None:
        return steer_by_imu(run.heading, dt, sensors)
    if run.route is not None:
        control = run.route
        before = control.phase
        duties = control.step(sensors, dt)
        control.report_time += dt
        if before != control.phase or (control.report_time >= 0.20 and control.phase not in ("done", "fault")):
            control.report_time = 0.0
            show_route(control.reference, control.points, control)
        return run.commands(duties)
    if run.straight is not None:
        control = run.straight
        before = control.phase
        duties = control.step(sensors, dt)
        control.report_time += dt
        if before != control.phase or (control.report_time >= 0.12 and control.phase != "fault"):
            control.report_time = 0.0
            phase = {
                "calibrating": "Калибровка нуля",
                "driving": "Коррекция позиции и курса",
                "holding": "Цель достигнута · удержание",
                "fault": control.error_message,
            }[control.phase]
            pose = control.position
            draw_straight(control.reference, control.target, pose.along, pose.cross, pose.speed, control.imu.yaw, phase)
        return run.commands(duties)
    readings = [sensors.get(encoder, {}).get("count") for encoder, _, _ in run.wiring]
    if any(not isinstance(value, int) for value in readings):
        run.phase = "fault"
        status("Стоп: пропали отсчёты энкодера.")
        return run.commands(ZERO)
    current = [sign * count for count, (_, _, sign) in zip(readings, run.wiring)]
    if run.phase in ("settling", "turn"):
        outward = run.phase == "settling"
        run.phase = "outward" if outward else "return"
        if run.pivot:
            if outward:
                run.origin = tuple(current)
                # Forward on the left and reverse on the right turn the nose to the right.
                target = [count + direction * run.distance
                          for count, direction in zip(current, (-1, -1, 1, 1))]
            else:
                target = run.origin
            # The fixed wheels scrub sideways. Stop inside an encoder band where
            # the remaining steering error is smaller than a static-friction step.
            run.leg = Leg(target, current, side_tolerance=160, wheel_tolerance=245)
            status("Разворот вправо: левые колёса вперёд, правые назад." if outward else
                   "Разворот влево: правые колёса вперёд, левые назад.")
        else:
            direction = 1 if outward else -1
            target = [count + direction * run.distance for count in current]
            run.leg = Leg(target, current)
            status(f"Вперёд на {run.distance:,} отсчётов." if outward else
                   f"Назад на {run.distance:,} отсчётов.")
        run.elapsed = 2.0 * dt
    if run.elapsed + 1e-10 < FRAMES_PER_UPDATE * dt:
        run.elapsed += dt
        return {}
    duties, errors, arrived = run.leg.update(current, run.elapsed)
    run.elapsed = dt
    if arrived:
        if run.phase == "outward":
            run.phase, run.wait_frames = "turn", TURN_FRAMES - 1
            status("Остановка перед разворотом влево." if run.pivot else "Точка Б. Смена направления.")
        else:
            run.phase = "done"
            status("Развороты завершены. ШИМ на нуле." if run.pivot else "Точка А. ШИМ на нуле.")
        print("Заезд:", run.phase, "отсчёты", current, "ошибки", errors, flush=True)
        return run.commands(ZERO)
    if run.leg.updates >= CONTROL_LIMIT:
        run.phase = "fault"
        status("Стоп: цель по энкодерам не достигнута.")
        return run.commands(ZERO)
    return run.commands(duties)


@on_stop
def stop(scene):
    global run
    had_preview = run is not None and (run.heading is not None or run.straight is not None or run.route is not None)
    run = None
    if had_preview:
        preview_heading(scene)
