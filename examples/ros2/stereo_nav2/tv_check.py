"""Ablate masked total variation on stereo disparity. Renderer truth is used only for scoring."""
import argparse
import json
import math
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
import stereo


def capture_arena(directory):
    """Fixed viewpoints with the onboard stereo calibration, independent of either controller."""
    import sys

    from scene import ROOT, A, empty_arena, world
    sys.path.insert(0, str(ROOT/"tools"))
    from ke_editor import hidden

    directory.mkdir(parents=True, exist_ok=True)
    scene = directory/"Probe.kscene"
    data = empty_arena()
    views = [(0., 0., 0.), (1., 0., -45.), (1.6, -1., 0.), (3., -.9, 60.),
             (4., -.4, -15.), (5., .7, 0.)]
    for i, (forward, left, yaw) in enumerate(views):
        x, z = world(forward, left)
        data += (f'sensor "Обзор {i}"\n  object id {801+i} visible 1 locked 1\n'
                 f'  pose position {x} .78 {z} rotation -90 {yaw-math.degrees(A)} 0 color .1 .6 .8\n'
                 '  stereo width 512 height 256 fov 126 baseline 0.10 projector 1 noise 0 seed 0\nend\n')
    scene.write_text(data)
    with tempfile.TemporaryDirectory() as plugins, hidden(plugins=plugins) as ed:
        ed.scene_open(file=str(scene))
        for i in range(len(views)):
            ed.sensor_frame(sensor=801+i, truth=True, raw=True, file=str(directory/f"view{i}"))
    return [directory/f"view{i}" for i in range(len(views))]


def interpolate(data, valid):
    """Baseline: Gaussian-weighted mean of actual observations within a 7 x 7 window."""
    def blur(x):
        return cv2.GaussianBlur(x.astype(np.float32), (7, 7), 1.5, borderType=cv2.BORDER_CONSTANT)

    weight = blur(valid)
    return blur(np.where(valid, data, 0.))/np.maximum(weight, 1e-6), weight > .04


def tv(data, valid, weight=.55, iterations=48):
    """Masked quadratic fidelity plus isotropic TV. Unit pixel spacing, zero boundary flux."""
    u, support = interpolate(data, valid)
    obs = np.where(valid, data, 0.).astype(np.float32)
    # Do not propagate values through large gaps or treat an invalid pixel as a zero range.
    right = support[:, :-1] & support[:, 1:]
    down = support[:-1] & support[1:]
    px, py = np.zeros_like(u), np.zeros_like(u)
    extrapolated = u
    step = .34  # primal * dual * ||gradient||^2 <= .34^2 * 8 < 1
    denom = 1.+step*valid.astype(np.float32)
    for _ in range(iterations):
        px[:, :-1] += step*right*np.diff(extrapolated, axis=1)
        py[:-1] += step*down*np.diff(extrapolated, axis=0)
        scale = np.maximum(1., cv2.magnitude(px, py)/weight)
        px /= scale
        py /= scale
        div = px + py
        div[:, 1:] -= px[:, :-1]
        div[1:] -= py[:-1]
        updated = (u+step*(div+obs))/denom
        extrapolated = 2*updated-u
        u = updated
    return np.where(support, u, 0.), support


def score(estimate, depth, fb, test):
    error = np.abs(fb/np.maximum(.01, estimate[test])-depth[test])
    if not error.size:
        return None
    return {"n": int(error.size), "mae_cm": float(100*error.mean()),
                "p90_cm": float(100*np.percentile(error, 90)), "far_20cm_pct": float(100*np.mean(error > .2))}


def compare(disparity, depth, fb, seed, loss, sigma):
    rng = np.random.default_rng(seed)
    available = (disparity > 1.) & (disparity < 46.)
    kept = available & (rng.random(disparity.shape) >= loss)
    noisy = np.where(kept, disparity+rng.normal(0., sigma, disparity.shape), 0.).astype(np.float32)
    baseline, support = interpolate(noisy, kept)
    median = cv2.medianBlur(np.where(kept, noisy, baseline), 5)
    start = time.perf_counter()
    restored, _ = tv(noisy, kept)
    elapsed = 1000*(time.perf_counter()-start)
    # Evaluation starts here. Both estimates are frozen before inspecting the reference.
    missing = (depth >= .4) & (depth <= 4.) & available & ~kept
    edge = cv2.dilate(depth, np.ones((3, 3), np.uint8))-cv2.erode(depth, np.ones((3, 3), np.uint8)) > .25
    test = missing & support
    rows = {"seed": seed, "loss": loss, "sigma_px": sigma, "tv_ms": elapsed,
            "withheld": int(missing.sum()), "supported": int(test.sum())}
    for name, est in [("gauss", baseline), ("median", median), ("tv", restored)]:
        rows[name] = score(est, depth, fb, test)
        rows[name+"_edges"] = score(est, depth, fb, test & edge)
    return rows


def check(prefix, seeds):
    prefix = str(prefix)
    frame = json.loads(Path(prefix+"_camera.json").read_text())
    shape = (frame["height"], frame["width"])
    cv2.setNumThreads(2)
    eyes = [cv2.cvtColor(np.fromfile(prefix+"_"+eye+".rgb", np.uint8).reshape(*shape, 3), cv2.COLOR_RGB2GRAY)
            for eye in ("left", "right")]
    disp = stereo.matcher().compute(*eyes).astype(np.float32)/16.
    depth = np.fromfile(prefix+"_depth.f32", "<f4").reshape(shape)
    for loss in (.3, .6, .85):
        for seed in range(seeds):
            row = compare(disp, depth, frame["fx"]*frame["baseline_m"], seed, loss, .5)
            print(json.dumps(dict(view=Path(prefix).name, **row)), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("prefix", type=Path, help="sensor_frame prefix, or output directory with --arena")
    parser.add_argument("--arena", action="store_true")
    parser.add_argument("--seeds", type=int, default=5)
    args = parser.parse_args()
    for prefix in capture_arena(args.prefix) if args.arena else [args.prefix]:
        check(prefix, args.seeds)


if __name__ == "__main__":
    main()
