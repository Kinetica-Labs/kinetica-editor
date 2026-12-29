"""DEPZ terminal. Follow Nav2 reference paths with the installed sensor controllers."""

import bisect
import json
import math
import os
import runpy
import sys
from pathlib import Path

from kinetica import plugin
from kinetica.plugin import on_play, on_stop, on_tick, ui

PLUGINS = Path(__file__).resolve().parent.parent
YARD = PLUGINS.parent / "ros2/depz_yard"
sys.path.insert(0, str(YARD))
from fetch_controller import DEST

installed = DEST / "arena"
nearby = PLUGINS.parents[2] / "kinetica-plugins/arena"
ARENA = Path(os.environ.get("KE_ARENA", installed if installed.is_dir() else nearby))
sys.path[:0] = [
    str(ARENA),
    str(PLUGINS / "lumi_follow"),
    str(PLUGINS / "quad_attitude"),
    str(PLUGINS / "car_path_follow"),
]
import detour
from director import YardDirector
from stairs import climb_profile, inspect_dock
from yard import DRONE_X, FLEET, FOLD, stable


class Route:
    def __init__(self, points):
        self.points = [points[0]]
        self.s = [0.0]
        for p in points[1:]:
            gap = math.dist(p, self.points[-1])
            if gap > 1e-5:
                self.s.append(self.s[-1] + gap)
                self.points.append(p)

    def at(self, d):
        if d <= 0:
            return self.points[0]
        if d >= self.s[-1]:
            return self.points[-1]
        i = bisect.bisect_right(self.s, d)
        t = (d - self.s[i - 1]) / (self.s[i] - self.s[i - 1])
        return [a + (b - a) * t for a, b in zip(self.points[i - 1], self.points[i])]

    def reference(self, t, speed):
        # A moving position reference, with eased acceleration, deceleration and corners.
        u = max(0, min(1, t * speed / self.s[-1]))
        d = self.s[-1] * u * u * (3 - 2 * u)
        window = min(0.30, d, self.s[-1] - d)
        return [
            sum(axis) / 9
            for axis in zip(*(self.at(d + i * window / 4) for i in range(-4, 5)))
        ]


class DogView:
    """Give the single-platform arena adapter only the Go2 joint and sensor inventory."""

    def __init__(self, ed):
        self.scene_get = ed.scene_get
        self.objects = [o for o in ed.scene_list()["objects"] if 2000 <= o["id"] < 2900]

    def scene_list(self):
        return {"objects": self.objects}


mission = {}


@on_stop
def stop(scene):
    mission.clear()


@on_play
def start(scene):
    mission.clear()
    if not scene.ed.component_list(type="depz_yard.lumi_follow")["components"]:
        return
    if not (ARENA / "judge.py").is_file():
        raise RuntimeError("Run bash examples/ros2/depz_yard/run.sh --setup or set KE_ARENA")
    import judge

    stairs = inspect_dock(scene.ed)
    dog = judge.Robot(DogView(scene.ed))
    gait = judge.load_controller(str(ARENA / "examples/dog-nav/recovery.py")).make(
        {
            "joints": sorted(dog.joints),
            "sensors": dog.described(),
            "rate_hz": 60,
            "course": "flat",
            "seed": 4,
            "params": {"speed": 0.40, "avoid": 0.0, "near": 0.48},
            "goal": None,
        }
    )
    plans = json.loads((YARD / "routes.json").read_text())
    park = FLEET["Husky"][5]
    obstacles = scene.ed.scene_list(tag="nav2_obstacle")["objects"]
    bypass = bool(stairs and obstacles)
    if bypass:
        detour.check_box(scene.ed, obstacles)
    if stairs:
        park = (stairs["park"], park[1], stairs["z"])
        plans["Husky"] = detour.route() if bypass else [plans["Husky"][0], list(park[::2])]
        plans["Husky"][-1] = list(park[::2])
    mission.update(
        stairs=stairs,
        bypass=bypass,
        park=park,
        dog=dog,
        gait=gait,
        flat=dict(gait.p),
        clock=0.0,
        routes={k: Route(v) for k, v in plans.items()},
        settled=0.0,
        launch=None,
        clear=None,
        scans=0,
        scan_ns=-1,
        stage=f"Подъезд · ступеней {stairs['count']}" if stairs else "Транспортировка",
    )


def survey(scan, fix, stand):
    """Check the measured ground patch across the planned detour, not a body or a contact."""
    from voxel_map import rays

    stamp = scan.get("sample_ns", -1)
    if stamp <= mission["scan_ns"]:
        return
    mission["scan_ns"] = stamp
    distances = scan.get("ranges") or []
    if len(distances) != 2880 or scan.get("problem"):
        mission["scans"] = 0
        return
    if "rays" not in mission:
        mission["rays"] = rays(
            {"rays_h": 180, "rays_v": 16, "fov_h_deg": 360, "fov_v_deg": 59}
        )
    x, y, z = fix["position"]
    cells = set()
    blocked = False
    q = stand.q
    for ray, d in zip(mission["rays"], distances):
        if not d or not 1.0 < d < 4.0:
            continue
        _, a, b, c = quad["mul"](quad["mul"](q, (0, *ray)), quad["conjugate"](q))
        px, py, pz = x + a * d, y + 0.027 + c * d, z - b * d
        if abs(px - 1.14) < 0.40 and abs(pz + 1.95) < 0.52:
            py -= 0.458
            if abs(py) < 0.12:
                cells.add((round(px * 5), round(pz * 5)))
            if 0.16 < py < 1.1:
                blocked = True
    mission["patch"] = len(cells)
    mission["scans"] = mission["scans"] + 1 if len(cells) >= 4 and not blocked else 0


@on_tick
def follow(scene, dt, sensors):
    if not mission:
        return {}
    m = mission
    t = m["clock"]
    m["clock"] += dt

    if t >= m.get("read_goal", 0):
        m["read_goal"] = t + 0.2
        xyz = scene.ed.scene_get(id=2043, line="shape", key="position", count=3)[
            "values"
        ]
        x, _, z = xyz
        dock = m["stairs"]
        if dock:
            valid = (
                dock["upper_start"] + 0.26 <= x <= dock["end"] - 0.26
                and dock["left"] + 0.25 <= z <= dock["right"] - 0.25
            )
        else:
            valid = 1.38 <= x <= 3.56 and -2.88 <= z <= 0.19
        m["destination"] = [x, z] if valid else None

    def setpoint(name, x, y, z):
        _, offset, _, goal, *_ = FLEET[name]
        plugin._frame.goals[str(offset + goal)] = {
            "position": [x, y, z],
            "rotation": [0.0, 0.0, 0.0],
        }

    # Wait for all three receivers. A lost fix restarts the dwell.
    if m["bypass"] and m["clear"] is not None and "lumi" not in m:
        ready = detour.ready_for_lumi(sensors, m["park"], m["destination"])
        m["held"] = m.get("held", 0.0) + dt if ready else 0.0
        if m["held"] >= 0.25:
            m["lumi"] = t
    lumi_start = m.get("lumi", t) if m["bypass"] else 2.0
    for name, delay, speed in [("Husky", 2.0, 0.38), ("Lumi", lumi_start, 0.19)]:
        x, z = m["routes"][name].reference(t - delay, speed)
        setpoint(name, x, 0.03, z)
    drone = sensors.get(4032, {})
    truck = sensors.get(1075, {})
    if m.get("parked") and "rise" not in m:
        m["rise"] = t
        m["stage"] = "Остановка · Go2 встаёт"
    if m["launch"] is None:
        ready = (
            m.get("parked")
            and t - m["rise"] > 1.6
            and stable(truck, m["park"], 0.19, 0.18)
            and stable(drone, (m["park"][0] + DRONE_X, 0.50, m["park"][2]), 0.12, 0.18)
            and 0.43 < drone["position"][1] < 0.61
            and math.hypot(
                *sensors.get(4029, {}).get(
                    "rate", sensors.get(4029, {}).get("gyro", [100])
                )
            )
            < 0.16
        )
        m["settled"] = m["settled"] + dt if ready else 0.0
        if m["settled"] > 0.60:
            m["launch"] = t
            m["stage"] = "Взлёт"
            m["origin"] = drone["position"]
            quad["active"].append(m["stand"])
    if m["launch"] is not None:
        elapsed = t - m["launch"]
        u = min(1, max(0, (elapsed - 1.25) / 2.6))
        ease = u * u * (3 - 2 * u)
        x, z = m["routes"]["E58"].reference(elapsed - 4.0, 0.58)
        ox, oy, oz = m["origin"]
        dx, dz = m["routes"]["E58"].points[0]
        setpoint(
            "E58",
            x + (ox - dx) * (1 - ease),
            oy - 0.02 + (1.76 - oy + 0.02) * ease,
            z + (oz - dz) * (1 - ease),
        )
        if m["stairs"]:
            # Ground profile from the document, drone clearance from the receiver.
            if (
                m["clear"] is None
                and elapsed > 4
                and not drone.get("problem")
                and drone.get("position")
                and drone["position"][1] > 1.35
                and stable(truck, m["park"], 0.08, 0.2)
                and m["destination"]
            ):
                m["clear"] = t
                m["stage"] = "Сход на площадку"
        elif m["clear"] is None and elapsed > 4.0:
            m["stage"] = "Разведка"
            if (
                stable(drone, FLEET["E58"][5], 0.18, 0.23)
                and abs(drone["position"][1] - 1.78) < 0.16
            ):
                scan = (
                    {}
                    if os.getenv("KE_YARD_MUTE_LIDAR") == "1"
                    else sensors.get(4420, {})
                )
                survey(scan, drone, m["stand"])
                if m["scans"] >= 4:
                    m["clear"] = t
                    m["stage"] = "Участок обследован · Go2"
            else:
                m["scans"] = 0
    if "lumi" in m:
        m["stage"] = "Люми · вторая доставка"
    if int(t * 60) % 12 == 0:
        stage = m["stage"] if m["destination"] else "Цель вне площадки"
        plugin.show(stage=stage, cells=m.get("patch", 0))
    if m.get("reported") != m["stage"] and os.getenv("KE_YARD_EVENTS"):
        with Path(os.environ["KE_YARD_EVENTS"]).open("a") as out:
            print(
                json.dumps(
                    {
                        "time": t,
                        "stage": m["stage"],
                        "launch": m["launch"],
                        "bypass": m["bypass"],
                        "lumi": m.get("lumi"),
                        "clear": m["clear"],
                        "scans": m["scans"],
                        "cells": m.get("patch", 0),
                    }
                ),
                file=out,
            )
        m["reported"] = m["stage"]
    gait, dog = m["gait"], m["dog"]
    # Hold the installed servo angles while riding. Calibrate odometry only once parked.
    if m["launch"] is None or t - m["launch"] < 3.0:
        u = 1.0
        if "rise" in m:
            u = max(0.0, 1.0 - (t - m["rise"]) / 1.55)
        angle = 0.90 + (FOLD - 0.90) * u * u * (3 - 2 * u)
        angles = {"hip": 0.0, "thigh": angle, "calf": -2 * angle}
        return {
            ident: {"target": angles[key.split("_")[1]]}
            for key, ident in dog.joints.items()
        }
    fix = sensors.get(2040, {})
    if not fix.get("position") or fix.get("problem"):
        return {}
    here = fix["position"][::2]
    if "dog_origin" not in m:
        m["dog_origin"] = here
        m["walk_start"] = t
    destination = m["destination"]
    target = here if m["clear"] else m["dog_origin"]
    if m["clear"] and destination and m["stairs"]:
        dock = m["stairs"]
        gait.p.update(climb_profile(dock, here[0], m["flat"], detour=m["bypass"]))
        target = (
            destination
            if here[0] > dock["upper_start"] + 0.25
            else [destination[0], dock["z"]]
        )
        if "lumi" not in m and here[0] > dock["lower_end"] - 0.25:
            m["stage"] = (
                "Подъём" if here[0] < dock["upper_start"] + 0.25 else "Верхняя площадка"
            )
    elif m["clear"] and destination:
        if here[0] > 0.91:
            m["landed"] = True
        if not m.get("landed"):
            target = [1.85, -2.55]
        else:
            target = [
                a + (b - a) * min(1.0, 0.84 / max(0.01, math.dist(here, destination)))
                for a, b in zip(here, destination)
            ]
    gait.goal = [a - b for a, b in zip(target, m["dog_origin"])]
    readings = dog.see([r for k, r in sensors.items() if 2000 <= k < 2900])
    return {
        dog.joints[k]: {"target": float(v)}
        for k, v in gait.act(readings, t - m["walk_start"]).items()
    }


# Register the reference hook before the existing sensor controllers.
import lumi_follow  # noqa: F401 - registers balance hooks

car = runpy.run_path(str(PLUGINS / "car_path_follow/plugin.py"))
quad = runpy.run_path(str(PLUGINS / "quad_attitude/plugin.py"))


@on_play
def disarm(scene):
    if mission:
        # Zero initial shaft speeds, no rotor actuation until a stable docking fix.
        mission["stand"] = quad["active"].pop()


# The director only writes view operations. The same shot list also drives offline capture.

operator = {}


@plugin.command(label="Автооператор")
def cinema(scene):
    if operator:
        return
    if not scene.ed.scene_list(tag="walk_surface")["objects"]:
        plugin.show(shot="Откройте DEPZ-Detour или DEPZ-Stairs")
        return
    operator.update(
        director=YardDirector(),
        previous=scene.ed.view_get(),
        layers=scene.ed.view_show(),
        debug=scene.ed.view_debug(),
    )
    scene.ed.view_show(signals=False, drawings=False, marks=False, lens_grid=False)
    plugin.show(shot="Авто · нажмите «Пуск»" if not mission else "Авто")


@plugin.command(label="Ручная камера")
def manual(scene):
    if not operator:
        return
    view, layers, debug = operator["previous"], operator["layers"], operator["debug"]
    operator.clear()
    scene.ed.view_through(camera=0)
    scene.ed.view_look(eye=view["eye"], target=view["target"])
    if view.get("through"):
        scene.ed.view_through(camera=view["through"])
    elif view.get("follow_body"):
        scene.ed.view_follow(body=view["follow_body"])
    scene.ed.view_show(
        **{k: layers[k] for k in ("signals", "marks", "cards", "labels", "lens_grid")}
    )
    scene.ed.view_debug(**{k: debug[k] for k in ("colliders", "contacts", "sensors", "stride")})
    plugin.show(shot="Ручная")


@on_stop
def end_take(scene):
    manual(scene)


@on_tick(world=True)
def operate(scene, dt, bodies):
    if not operator or not mission.get("stairs"):
        return
    director = operator["director"]
    actors = {
        name: bodies[offset + body]["position"]
        for name, (_, offset, body, *_) in FLEET.items()
    }
    previous = director.shot
    director.frame(scene.ed, mission["clock"] - dt, actors, mission)
    if previous != director.shot:
        plugin.show(shot=director.shot)


ui.panel(
    "DEPZ · Terminal",
    ui.row(ui.button(cinema), ui.button(manual)),
    ui.value("shot", "Камера", "Ручная"),
    ui.value("stage", "Этап"),
    ui.value("cells", "Ячеек пола"),
    ui.value("x", "Husky · X, м"),
    ui.value("z", "Husky · Z, м"),
    ui.value("rotor_rpm", "E58 · об/мин"),
)


@on_tick
def brake(scene, dt, sensors):
    if not mission:
        return
    fix = sensors.get(1075, {})
    if stable(fix, mission["park"], 0.038 if mission["bypass"] else 0.11, 0.30):
        mission["parked"] = True
    if mission.get("parked"):
        drive = car["cars"][0]
        effort = (
            0.045
            if mission["clear"] and mission["clock"] - mission["clear"] < 3.0
            else 0.0
        )
        return drive.command(effort, 0.0)
