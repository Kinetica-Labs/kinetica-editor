"""Record synchronous front stereo measurements and separate axle labels in a hidden Kinetica."""
import argparse
import math
import os
from pathlib import Path
import runpy
import shutil
import tempfile
from unittest.mock import patch

import cv2
import numpy as np

from ke_editor import EDITOR_DIR, hidden

SCENES = Path(EDITOR_DIR) / "examples/scenes/depz"
SCENE = SCENES / "depz_balance_memory.kscene"
SCRIPTS = Path(str(SCENE) + ".graph")
OUT = Path(EDITOR_DIR) / "outputs/depz_odometry/front"
Balance = runpy.run_path(str(SCENES / "depz_balance_live.kscene.graph.py"))["Balance"]
Tracker = runpy.run_path(str(SCRIPTS / "motion.py"))["Tracker"]
STEP = 6  # 60 Hz physics, 10 Hz measurements


def rig_graph(rng):
    """Excite the balance controller with independent, repeatable stick inputs."""
    graph = Balance()
    graph.node("odom", "code", "Одометрия", id=25, x=730, y=-230, file="odometry.py")
    graph.connect("fusion.wheel", "odom.wheel")
    graph.connect("fusion.pitch", "odom.pitch")
    graph.connect("imu.bodyOrientation", "odom.attitude")
    for i, port, hz, amp, bias in (
        (10, "throttle", rng.uniform(.14, .26), .54, .14),
        (11, "turn", rng.uniform(.24, .44), rng.uniform(.27, .55), 0.),
    ):
        graph.node(port, "generator", port, id=i, x=1140, y=(i-10)*200,
                   generator=dict(signal="value", wave="sine", axis="y", amplitude=amp,
                                  bias=bias, frequency_hz=hz, phase_deg=rng.uniform(-90, 90), delay_s=1.6))
        graph.connect(port+".value", "balance."+port)
    return graph.document()


def setup(ed, scene, seed, friction):
    rng = np.random.default_rng(seed)
    ed.scene_open(file=str(scene))
    ed.scene_remove(id=16)
    for i in (74, 75):
        ed.scene_set(id=i, line="rigid", key="friction", values=[friction])
    ed.scene_set(id=80, line="imu", key="seed", values=[seed])
    # Keep the free test strip near the origin. Furniture only moves in Edit.
    for i, z in ((63, -1.), (66, 1.), (69, -1.)):
        for obj in range(i, i+3):
            ed.scene_set(id=obj, line="object", key="locked", values=[0])
        ed.scene_move(ids=list(range(i, i+3)), by=[rng.uniform(-.6, .6), 0., z*rng.uniform(1.5, 2.4)])
    for i, z in ((38, -1.), (57, 1.)):
        ed.scene_move(ids=list(range(i, i+3)), by=[rng.uniform(-4., .4), 0., -z*rng.uniform(.85, 1.45)])
    for i, z in ((25, -1.), (44, 1.)):
        ed.scene_move(ids=list(range(i, i+5)), by=[rng.uniform(-.4, .6), 0., z*rng.uniform(-.22, .85)])
    ed.graph_compile(document=rig_graph(rng), apply=True)
    for i in (6, 7, 25):
        ed.graph_edit(action="code_enable", id=i, on=True)
    ed.sim_step(frames=90, state=False)


def increment(a, b):
    """Displacement in the local frame at the start of the interval."""
    x, z, heading = a
    dx, dz = b[0]-x, b[1]-z
    c, s = math.cos(heading), math.sin(heading)
    return c*dx+s*dz, -s*dx+c*dz, math.remainder(b[2]-heading, math.tau)


def reference(state):
    shapes = {s["id"]: s["position"] for s in state["shapes"]}
    left, right = shapes[74], shapes[75]
    if shapes[73][1] < .50:
        raise ValueError("Robot tipped over")
    return (.5*(left[0]+right[0]), .5*(left[2]+right[2]),
            math.atan2(left[0]-right[0], right[2]-left[2]))


def consistent(left, right):
    """Round trip through rectified disparities. Both maps store positive shifts in 1/16 px."""
    if left.ndim != 2 or left.shape != right.shape:
        raise ValueError("Expected two equally sized disparity images")
    width = left.shape[1]
    x = np.arange(width, dtype=np.int32)[None, :]
    xr = x - (left.astype(np.int32)+8)//16
    back = np.take_along_axis(right, xr.clip(0, width-1), axis=1)
    valid = (left > 8) & (left < 95*16) & (back > 8) & (back < 95*16)
    valid &= (xr >= 0) & (xr < width) & (np.abs(back-left) <= 16)
    valid &= np.abs(16*(xr-x)+back) <= 16
    return np.where(valid, left, 0)


def image_features(disp, fx, baseline):
    """Pool valid normalized inverse depth separately from the fraction of valid pixels."""
    if disp.shape != (256, 512) or not 0 < fx*baseline < 1000:
        raise ValueError("Invalid stereo calibration or dimensions")
    valid = disp > 0
    inverse = np.clip(disp.astype(np.float32)*(.35/(16.*fx*baseline)), 0., 1.)
    pooled = cv2.resize(np.stack((inverse, valid), axis=-1), (32, 16), interpolation=cv2.INTER_AREA)
    total, fraction = pooled.transpose(2, 0, 1)
    return np.stack((np.divide(total, fraction, out=np.zeros_like(total), where=fraction > 0), fraction))


def capture(ed, sensor, stamp, folder, tracker, matcher):
    frame = ed.sensor_frame(sensor=sensor, raw=True, truth=False, file=str(folder/"pair"))
    if abs(frame["time"]-stamp) > .002:
        raise ValueError(f"Exposure mismatch {frame['time']} vs {stamp}")
    fx, baseline = frame["fx"], frame["baseline_m"]
    left, right = (np.fromfile(frame[eye], np.uint8).reshape(256, 512, 3) for eye in ("left", "right"))
    a, b = (cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) for rgb in (left, right))
    # Flip both images for the inverse search so that the same positive-disparity
    # matcher works in both directions, then restore right-eye pixel coordinates.
    disp = consistent(matcher.compute(a, b), matcher.compute(b[:, ::-1], a[:, ::-1])[:, ::-1])
    motion = tracker.update((sensor, stamp), left, disp, fx, baseline)
    estimate = (0., 0., 0., 0.)
    if motion is not None:
        dx, dy, dz = motion.translation
        turn = math.atan2(motion.rotation[2, 0], motion.rotation[0, 0])
        if abs(dy) < .04 and math.hypot(dx, dz) < .15 and abs(turn) < .25:
            estimate = dx, dz, turn, motion.inliers/220.
    return image_features(disp, fx, baseline), estimate


def record(ed, folder, count):
    matcher = cv2.StereoSGBM_create(0, 96, 5, 200, 800, 1, 63, 5, 40, 1,
                                   cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    tracker = Tracker(rear=False)
    images, visual, observed, labels = [], [], [], []
    previous = None
    for _ in range(count+1):
        state = ed.sim_step(frames=STEP)
        stamp = state["time"]
        nodes = {n["id"]: n for n in ed.graph_get()["nodes"]}
        for i in (6, 25):
            if abs(nodes[i]["sample_ns"]*1e-9 - stamp) > .002:
                raise ValueError("Odometry and physics timestamps disagree")
        odom, imu = nodes[25]["values"], nodes[6]["values"]
        pose = odom["x_m"], odom["z_m"], odom["yaw"]
        truth = reference(state)
        image, motion = capture(ed, 83, stamp, folder, tracker, matcher)
        if previous is not None:
            last_pose, last_truth = previous
            images.append(image)
            visual.append([motion])
            observed.append((*increment(last_pose, pose), imu["pitch"], imu["pitch_rate"]))
            labels.append(increment(last_truth, truth))
        previous = pose, truth
    ed.sim_stop()
    return dict(images=np.asarray(images, np.float16), visual=np.asarray(visual, np.float32),
                observed=np.asarray(observed, np.float32), labels=np.asarray(labels, np.float32))


def collect(output, scenes, count):
    cv2.setNumThreads(2)
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="ke-odo-") as tmp:
        folder = Path(tmp)
        scene = folder / SCENE.name
        scene.write_text(SCENE.read_text().replace("../../models/", str((SCENES/"../../models").resolve())+"/"))
        scripts = Path(str(scene)+".graph")
        scripts.mkdir()
        for name in ("balance.py", "fusion.py", "odometry.py"):
            shutil.copyfile(SCRIPTS/name, scripts/name)
        with patch.dict(os.environ, {"XDG_CONFIG_HOME": tmp, "XDG_DATA_HOME": tmp,
                                     "OPENBLAS_NUM_THREADS": "1", "KE_JOURNAL": tmp+"/api.jsonl"}), \
                hidden(plugins=tmp) as ed:
            try:
                for seed in scenes:
                    for friction in (1.05, .12):
                        dest = output / f"scene-{seed}-{friction:.2f}.npz"
                        if dest.exists():
                            raise FileExistsError(dest)
                        setup(ed, scene, seed, friction)
                        batch = record(ed, folder, count)
                        np.savez_compressed(dest, seed=seed, friction=friction, dt=STEP/60.,
                                            mask="lr1-valid-mean", **batch)
                        coverage = np.mean(batch["visual"][:, :, 3] > 0)
                        distance = np.linalg.norm(batch["labels"][:, :2], axis=1).sum()
                        print(dest.name, count, f"{distance:.2f} m, stereo {coverage:.0%}", flush=True)
            finally:
                ed.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--scenes", nargs="+", type=int, default=list(range(101, 111)))
    parser.add_argument("--count", type=int, default=80)
    args = parser.parse_args()
    collect(args.output, args.scenes, args.count)
