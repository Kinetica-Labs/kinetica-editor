"""Move the carrier goal as the translation gizmo does, with no UI or ROS."""

import math
import os
import runpy
import sys
from pathlib import Path

from yard import ROOT, SCENES

sys.path.insert(0, str(ROOT / "tools"))
from check_depz_navigation import Scene, event, plugin


def check(scene):
    scene.open(str(SCENES / "DEPZ-Carrier.kscene"))
    ed = scene.ed
    state = ed.sim_step(frames=0, state=True)
    assert all(j["built"] for j in state["joints"])
    goal = next(
        o["id"] for o in ed.scene_list()["objects"] if o["name"] == "Цель · Husky"
    )
    command = next(
        line for line in ed.scene_get(id=goal)["lines"] if line[0] == "shape"
    )
    start = command.index("position") + 1
    destination = list(command[start : start + 3])
    event(scene, "play")
    try:
        for duration, delta in [(14, None), (16, [1.6, 0, 1.25])]:
            if delta:
                ed.scene_move(ids=[goal], by=delta)
                destination = [a + b for a, b in zip(destination, delta)]
            tail = []
            support = 0
            for frame in range(duration * 60):
                sensors = ed.sensor_read()["sensors"]
                cmd = event(scene, "tick", dt=0.01666666753590107, sensors=sensors)
                if cmd:
                    scene.command(cmd)
                state = ed.sim_step(frames=1, state=True)
                positions = {s["id"]: s["position"] for s in state["shapes"]}
                pairs = {tuple(sorted((c["a"], c["b"]))) for c in state["contacts"]}
                if (1080, 2002) in pairs and (1080, 4003) in pairs:
                    support += 1
                error = math.dist(positions[1032][::2], destination[::2])
                if frame >= duration * 60 - 120:
                    tail.append(error)
                if frame % 120 == 0:
                    print(
                        round(state["time"], 1),
                        positions[1032],
                        round(error, 3),
                        support,
                        flush=True,
                    )
            print(
                "Maximum error over final 2 s:",
                max(tail),
                "m, both supported:",
                support / (duration * 60),
            )
            assert max(tail) < 0.15 and support > 0.90 * duration * 60
    finally:
        event(scene, "stop")


if __name__ == "__main__":
    os.environ.update(KE_PHYSICS_THREADS="1", KP_THREADS="1")
    folder = ROOT / "examples/plugins/car_path_follow"
    sys.path.insert(0, str(folder))
    plugin._link["name"] = folder.name
    runpy.run_path(str(folder / "plugin.py"), run_name="__plugin__")
    lib = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "build/libkinetica_c.so"
    with Scene.native(lib.resolve(), ROOT / "data") as scene:
        check(scene)
