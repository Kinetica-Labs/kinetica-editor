"""Record real SGBM observations labelled by the original corridor expert."""
import argparse
import math
import runpy
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
from ke_editor import Editor, hidden
from stereo_circuit import wall_pairs

ROOT = Path(__file__).resolve().parents[1]
SCENES = ROOT/"examples/scenes"
CNN = SCENES/"two_wheels_stereo_cnn.kscene.graph"
TEACHER = SCENES/"two_wheels_stereo.kscene.graph"
vision = runpy.run_path(str(CNN/"vision.py"))
opening = runpy.run_path(str(TEACHER/"camera.py"))["opening"]


def save_batch(directory, batch, index):
    images, labels = zip(*batch)
    np.savez(directory/f"{index:06}.npz", images=np.asarray(images, np.float16),
             labels=np.asarray(labels, np.float32))
    print(f"{index+1} frames   valid={sum(r[2] >= .35 for r in labels)}/{len(batch)}", flush=True)
    batch.clear()


def displaced(directory, frames, seed, scene):
    """Render recovery views in Edit. Only this offline teacher knows the road centre."""
    track = wall_pairs(scene)
    centre = track.mean(1)
    edges = track[:, 1] - track[:, 0]
    right = edges / np.linalg.norm(edges, axis=1, keepdims=True)
    rng = np.random.default_rng(seed)
    matcher = vision["stereo_matcher"]()
    batch = []
    directory.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix="ke-pose-") as folder, hidden(
            plugins=folder, env={"XDG_CONFIG_HOME": folder}) as editor:
        editor.scene_open(file=str(scene))
        for i in range(frames):
            j = rng.integers(len(centre))
            lateral = rng.uniform(-.46, .46)
            pos = centre[j] + lateral * right[j]
            yaw = math.atan2(-right[j, 0], right[j, 1]) + rng.uniform(-.58, .58)
            tilt = rng.uniform(-.30, .035)
            editor.scene_set(id=2, line="shape", key="position", values=[pos[0], .66, pos[1]])
            editor.scene_set(id=2, line="shape", key="rotation",
                             values=[0., -math.degrees(yaw), math.degrees(tilt)])
            frame, disp = vision["read_pair"](editor, 24, folder, matcher)
            image = vision["pool"](disp, frame["fx"], frame["baseline_m"])
            dx, dz = centre[(j+4) % len(centre)] - pos
            aim = math.remainder(math.atan2(dz, dx)-yaw, math.tau)
            batch.append((image, (i, aim, image[1].mean(), math.sin(tilt), 0.)))
            if len(batch) == 128 or i == frames-1:
                save_batch(directory, batch, i)


def record(client, directory, frames, hz):
    directory.mkdir(parents=True, exist_ok=False)
    matcher = vision["stereo_matcher"]()
    last = -1.
    batch = []
    with tempfile.TemporaryDirectory(prefix="ke-cnn-") as folder:
        for i in range(frames):
            started = time.monotonic()
            nodes = {n["id"]: n for n in client.graph_get()["nodes"]}
            if nodes[17]["path"] not in (str(TEACHER/"pilot.py"), str(CNN/"pilot.py")):
                raise RuntimeError("Open the stereo circuit with the pilot enabled")
            w, x, y, z = nodes[1]["values"]["bodyOrientation"]
            speed = nodes[22]["values"]["speed_mps"]
            sine = 2.*(x*y+w*z)
            frame, disp = vision["read_pair"](client, 24, folder, matcher)
            stamp = frame["time"]
            if stamp < last:
                break
            if stamp > last:
                last = stamp
                fx, base = frame["fx"], frame["baseline_m"]
                aim, quality = opening(disp, fx, base, sine)
                pooled = vision["pool"](disp, fx, base)
                batch.append((pooled, (stamp, aim, quality, sine, speed)))
            if len(batch) >= 128 or (i == frames-1 and batch):
                save_batch(directory, batch, i)
            time.sleep(max(0., 1./hz-(time.monotonic()-started)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--frames", type=int, default=2048)
    parser.add_argument("--hz", type=float, default=12.)
    parser.add_argument("--displaced", action="store_true", help="Render off-centre views in a hidden editor")
    parser.add_argument("--scene", type=Path, help="Training circuit for --displaced")
    parser.add_argument("--seed", type=int, default=521, help="Use a different seed for held-out poses")
    args = parser.parse_args()
    cv2.setNumThreads(2)
    if args.displaced:
        displaced(args.directory, args.frames, args.seed, (args.scene or TEACHER.with_suffix("")).resolve())
    elif args.scene:
        parser.error("--scene requires --displaced")
    else:
        editor = Editor(src="plugin:stereo_cnn")
        try:
            record(editor, args.directory, args.frames, args.hz)
        finally:
            editor.close()
