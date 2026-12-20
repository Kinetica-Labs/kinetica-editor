"""Capture a short Sprint drive or replay its Q4 frames through Python and the native pilot."""
import argparse
import os
from pathlib import Path
import runpy
import socket
import statistics
import tempfile
import time

import numpy as np

from ke_editor import EDITOR_DIR, hidden

SCENE = Path(EDITOR_DIR) / "examples/scenes/depz/depz_two_wheels_stereo_sprint.kscene"
GRAPH = Path(str(SCENE) + ".graph")


def capture(path):
    """Use an isolated editor. Store only matcher output, never simulation depth truth."""
    vision = runpy.run_path(str(GRAPH / "vision.py"))
    matcher = vision["stereo_matcher"]()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    frames = []
    with tempfile.TemporaryDirectory(prefix="ke-sprint-") as tmp, hidden(
            port=port, plugins=tmp, env={"XDG_CONFIG_HOME": tmp, "KE_EDITOR_PORT": str(port)}) as editor:
        editor.scene_open(file=str(SCENE))
        for node in (22, 17, 4):
            editor.graph_edit(action="code_enable", id=node, on=True)
        sensor = next(n["object"] for n in editor.graph_get()["nodes"] if n["id"] == 24)
        editor.sim_play()
        stamp = None
        deadline = time.monotonic() + 60
        while len(frames) < 32:
            if time.monotonic() > deadline:
                raise TimeoutError("Missing fresh stereo frames")
            frame, disp = vision["read_pair"](editor, sensor, tmp, matcher)
            if stamp != frame["time"]:
                frames.append(disp)
                stamp = frame["time"]
            time.sleep(.04)
        editor.sim_stop()
    with path.open("xb") as target:
        np.savez_compressed(target, disp=np.stack(frames), fx=frame["fx"], baseline=frame["baseline_m"])


def replay(path, library):
    with np.load(path, allow_pickle=False) as data:
        frames, fx, baseline = data["disp"], float(data["fx"]), float(data["baseline"])
    if frames.shape != (32, 256, 512) or frames.dtype != np.int16:
        raise ValueError("Expected 32 signed Q4 frames, each 512x256")
    os.environ.update(KE_SPRINT_PYTHON="0", KE_STEERING_PYTHON="0", KE_STEREO_CNN_DROP="0")

    def load(name, native):
        return runpy.run_path(str(GRAPH / (name + ".py")), init_globals={
            "KINETICA_LIBRARY": str(library.resolve()) if native else None})

    pilots = [load("pilot", native) for native in (False, True)]
    motors = [load("balance", native)["compute"] for native in (False, True)]
    if pilots[1]["pilot"] is None:
        raise RuntimeError("Native pilot unavailable")
    if pilots[0]["KINETICA_WEIGHT_ID"] != pilots[1]["KINETICA_WEIGHT_ID"]:
        raise ValueError("Different model weights")
    streams = [p["stream"] for p in pilots]
    peaks = np.zeros(5)
    for i, frame in enumerate(frames):
        def evaluate(stream, motor):
            image = stream.pool(frame, fx, baseline)
            values, stages = stream.encode(image)
            shown = np.concatenate([np.ravel(a) for _, a in stages] + [np.ravel(a) for a in values[:-1]])
            # Isolate the effect of prediction errors with the same synthetic feedback in both controllers.
            stick = np.array(values[-1])
            wheels = motor(*stick, .01, .02, .1, -.4, (1., 0., 0., 0.), dt=1/60)
            return image[0], image[1], shown, stick, np.asarray(wheels)

        ref, actual = [evaluate(stream, motor) for stream, motor in zip(streams, motors)]
        errors = np.array([np.abs(a-b).max() for a, b in zip(ref, actual)])
        if not np.all(errors <= [1e-6, 0., 2e-5, 1e-5, 1e-4]):
            raise ValueError(f"Frame {i} from {path}, maximum errors {errors}, expected {ref[-2:]}, got {actual[-2:]}")
        peaks = np.maximum(peaks, errors)
    print("Peak absolute error (normalized depth, mask, inspector, stick, wheel rad/s)", peaks)
    times = [[], []]
    for trial in range(13):
        for k in (trial % 2, 1 - trial % 2):
            stream = streams[k]
            start = time.perf_counter_ns()
            for frame in frames:
                if stream.observe(stream.pool(frame, fx, baseline)) is None:
                    raise ValueError("Insufficient support to time inference")
            if trial:
                times[k].append((time.perf_counter_ns() - start) / len(frames) / 1e6)
    print("Median ms/frame (Python, C++)", *map(statistics.median, times))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frames", type=Path)
    parser.add_argument("library", type=Path)
    parser.add_argument("--capture", action="store_true", help="Run bundled Sprint graph code and create a new NPZ")
    args = parser.parse_args()
    if args.capture:
        if args.frames.exists():
            parser.error("Choose a new capture path")
        capture(args.frames)
    replay(args.frames, args.library)
