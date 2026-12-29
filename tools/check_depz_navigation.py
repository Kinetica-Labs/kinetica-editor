"""Run a saved DEPZ route with its plugin in lockstep. Only the evaluator reads body poses."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import runpy
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
from kinetica import Scene, plugin

# A separate process per robot keeps component registrations and the two plugin namespaces isolated.
ROUTES = {
    "husky": ("Husky DEPZ — площадка", "car_path_follow", 32, 60, 30, 0.15),
    "go2": ("Go2 DEPZ — парк", "arena", 2, 43, 65, 0.30),
}


def event(scene, name, **args):
    plugin._frame.shown, plugin._frame.draws, plugin._frame.goals = {}, [], {}
    return plugin._run_hooks(scene, name, args)


def run(scene, args, controller, trace, folder):
    title, _, body, marker, seconds, radius = ROUTES[args.robot]
    path = ROOT / "examples/scenes" / (title + ".kscene")
    if args.seed_offset:
        # Reproduce a different stream of noisy measurements without changing the user's scene.
        def shift(match):
            return match[1] + str((int(match[2]) + args.seed_offset) % (2 ** 32))

        text, count = re.subn(r"((?:imu|gnss|lidar) noise 1 seed )(\d+)", shift, path.read_text(encoding="utf-8"))
        if not count:
            raise RuntimeError(f"No noisy motion or range sensors in {path.name}")
        path = Path(folder) / path.name
        path.write_text(text.replace("../models/", (ROOT / "examples/models").as_posix() + "/"), encoding="utf-8")
    scene.open(str(path))
    ed = scene.ed
    if args.engine == "realtime":
        ed.world_set(line="physics", key="engine", values=["kinetica-physics"])
        ed.world_set(line="physics", key="solver", values=["box_step"])
    ed.sim_step(frames=0, state=False)
    state = ed.sim_state()
    expected = "CPU: Realtime" if args.engine == "realtime" else "Box3D"
    if expected not in state["engine"] or not state["joints"] or not all(j["built"] for j in state["joints"]):
        raise RuntimeError(f"Wrong engine or missing joints in {title}: {state['engine']}")
    shape = next(line for line in ed.scene_get(id=marker)["lines"] if line[0] == "shape")
    i = shape.index("position")
    goal = shape[i + 1], shape[i + 3]
    frames = 60 * seconds
    first = None
    peak_tilt = peak_tail = 0.0
    contacts = set()
    commands = 0
    event(scene, "play")
    try:
        for frame in range(frames + 1):
            if state["frame"] != frame:
                raise RuntimeError(f"Expected frame {frame}, got {state['frame']}")
            pose = next(o for o in state["shapes"] if o["id"] == body)
            x, _, z = pose["position"]
            roll, _, pitch = map(math.radians, pose["rotation"])
            tilt = math.degrees(math.acos(math.cos(roll) * math.cos(pitch)))
            gap = math.dist((x, z), goal)
            if not math.isfinite(gap + tilt):
                raise RuntimeError(f"Non-finite pose at frame {frame}")
            peak_tilt = max(tilt, peak_tilt)
            if first is None and gap < radius:
                first = frame / 60
            if frame >= frames - 120:
                peak_tail = max(gap, peak_tail)
            if args.robot == "go2":
                for hit in state["contacts"]:
                    for obstacle in (hit["a"], hit["b"]):
                        if 44 <= obstacle <= 58 and (hit["force"] or 0) > 0:
                            contacts.add(obstacle)
            if trace:
                row = dict(frame=frame, xyz=pose["position"], dist=gap, tilt=tilt)
                if args.robot == "go2":
                    dog = controller["_live"][body][0]
                    row.update(cmd=dog.cmd, yaw_rate=dog.att.w_yaw, feet=dog.foot, stand=dog.stand)
                else:
                    car = controller["cars"][0]
                    row.update(odom=[car.x, car.z], phase=car.phase, estimated=car.distance)
                print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=trace)
            if frame == frames:
                break
            readings = ed.sensor_read()["sensors"]
            if any("truth" in sensor for sensor in readings):
                raise RuntimeError("sensor_read leaked simulator truth")
            # Match the editor's frame interval rounded to a single-precision Real.
            command = event(scene, "tick", dt=0.01666666753590107, sensors=readings)
            if command:
                scene.command(command)
                commands += 1
            state = ed.sim_step(frames=1, state=True)
        if args.robot == "husky":
            settled = controller["cars"][0].phase == "У цели"
        else:
            settled = controller["_live"][body][0].stand
        passed = bool(commands and settled and peak_tail < radius and peak_tilt < 60 and not contacts)
        return dict(robot=args.robot, engine=state["engine"], seed_offset=args.seed_offset,
                    seconds=seconds, first_s=first, final_m=gap,
                    last_two_s_max_m=peak_tail, peak_tilt_deg=peak_tilt, obstacles=sorted(contacts),
                    settled=settled, passed=passed)
    finally:
        event(scene, "stop")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=ROUTES)
    parser.add_argument("--engine", choices=("realtime", "box3d"), default="realtime")
    parser.add_argument("--library", type=Path, default=ROOT / "build/libkinetica_c.so")
    parser.add_argument("--arena", type=Path, default=ROOT.parent / "kinetica-plugins/arena")
    parser.add_argument("--seed-offset", type=int, default=0, help="Offset noisy IMU, GNSS and lidar seeds in a temporary scene")
    parser.add_argument("--trace", type=argparse.FileType("w", encoding="utf-8"))
    args = parser.parse_args()
    os.environ.update(KE_EDITOR=str(ROOT), KE_ROS2_SOURCED="1", KE_PHYSICS_THREADS="1", KP_THREADS="1", KP_DEVICE="cpu")
    name = ROUTES[args.robot][1]
    folder = args.arena.resolve() if name == "arena" else ROOT / "examples/plugins" / name
    if name == "arena":
        # Keep this offline replay out of ROS even on machines with a sourced ROS environment.
        sys.modules["rclpy"] = None
    sys.path.insert(0, str(folder))
    plugin._link["name"] = name
    controller = runpy.run_path(str(folder / "plugin.py"), run_name="__plugin__")
    with tempfile.TemporaryDirectory() as folder, Scene.native(args.library.resolve(), ROOT / "data") as scene:
        result = run(scene, args, controller, args.trace, folder)
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
