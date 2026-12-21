"""Compare solvers on the same assembly. Requires scipy for the editor's Y-X-Z rotations."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import sys

from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
import kinetica as ke


def measure(state, stack):
    bodies = {body["id"]: body for body in state["shapes"]}
    joints = {joint["id"]: joint for joint in state["joints"]}
    if len(bodies) != 51 + len(stack) or len(joints) != 5 or not all(j["built"] for j in joints.values()):
        raise RuntimeError("missing bodies or unbuilt joints")
    for body in bodies.values():
        for field in ("position", "rotation", "velocity", "angular_velocity"):
            if not all(map(math.isfinite, body[field])):
                raise RuntimeError(f"invalid {field} on body {body['id']}")

    def position(i):
        return bodies[i]["position"]

    def anchor(i, local):
        x, y, z = bodies[i]["rotation"]
        return Rotation.from_euler("YXZ", [y, x, z], degrees=True).apply(local) + position(i)

    # Distances between the paired anchors of 48, 50, 52, 54 and 57.
    # The slider is free along X, so only its transverse error counts.
    gaps = [math.dist(position(46), [-1.65, 1.45, 0]),
            math.dist(anchor(47, [0, 0, -.04]), anchor(46, [0, .12, 0])),
            math.dist(anchor(51, [0, .41, 0]), anchor(47, [-.45, 0, .11])),
            math.dist(position(53), anchor(51, [0, -.37, 0])),
            math.dist(position(56)[1:], [.24, .35])]
    tower = {}
    if stack:
        x, y, z = position(stack[-1])
        tower = dict(top_drop_mm=1000 * (2.07 - y), top_drift_mm=1000 * math.hypot(x - 2.45, z + .45))
    return dict(time=state["time"], step_ms=state["step_ms"]["step"], **tower,
                gap_mm=1000 * max(gaps), rotor_rad_s=joints[48]["speed"],
                travel_m=position(56)[0] - 1.45, ball_y_m=position(73)[1],
                min_center_y_m=min(b["position"][1] for b in bodies.values() if not b.get("fixed")))


def run(mode, offset, batch, tower):
    if mode == "gpu":
        os.environ.pop("KP_DEVICE", None)
    else:
        # Initialize the shared worker pool with KP_THREADS via the host driver.
        os.environ["KP_DEVICE"] = "cpu"
    with ke.Scene() as scene:
        ed = scene.ed
        ed.world_get()
        ed.scene_open(file=str(ROOT / "tests/data/physics-lab.kscene"))
        if mode == "box":
            ed.world_set(line="physics", key="engine", values=["box3d"])
        elif mode in ("M", "host"):
            ed.world_set(line="physics", key="solver", values=["box_step" if mode == "M" else "mass"])
        elif mode == "gpu":
            ed.world_set(line="physics", key="gpu", values=[1])
        if batch:
            # Keep the joints, but remove callbacks which require eight trips to the engine.
            ed.scene_delete(ids=[49])
            ed.assembly_drive(joint=57, kind="velocity", dof="tx", velocity=.12, force=15)
        stack = []
        if tower:
            for i in range(12):
                cube = ed.scene_add(shape="box", role="rigid", density=350, size=[.18] * 3,
                                    name=f"Стек · {i + 1}", position=[2.45, .09 + .18 * i, -.45])
                stack.append(cube["id"])
        if offset != .06:
            ed.scene_set(id=73, line="shape", key="position", values=[1.73 + offset, 1.97, 1.04])
        expected = {"box": "Box3D", "K": "kinetica-physics", "M": "(CPU: BoxStep)",
                    "host": "(mass CPU)", "gpu": "(GPU: "}[mode]
        samples = []
        for frames in [1, 5] + [6] * 59:
            ed.sim_step(frames=frames, state=False)
            state = ed.sim_state()
            if expected not in state["engine"] or (mode == "K" and state["engine"] != expected):
                raise RuntimeError(f"requested {mode}, received {state['engine']}")
            samples.append(measure(state, stack))
    return dict(engine=state["engine"], offset_m=offset, batch=batch, tower=tower,
                median_ms=statistics.median(s["step_ms"] for s in samples[1:]),
                max_gap_mm=max(s["gap_mm"] for s in samples),
                min_center_y_m=min(s["min_center_y_m"] for s in samples),
                final=samples[-1])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["K", "M", "box", "host", "gpu"])
    parser.add_argument("--offset", type=float, default=.06, help="ball offset from the top box centre, metres")
    parser.add_argument("--batch", action="store_true", help="replace the servo and encoder with a constant speed drive")
    parser.add_argument("--stack", action="store_true", help="add twelve free cubes and measure the top cube")
    args = parser.parse_args()
    print(json.dumps(run(args.mode, args.offset, args.batch, args.stack), allow_nan=False, indent=2))
