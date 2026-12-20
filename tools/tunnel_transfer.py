"""Evaluate a frozen corridor pilot on an asymmetric spline in both directions."""
import argparse
import csv
import hashlib
import json
import runpy
from concurrent.futures import ThreadPoolExecutor
from functools import cached_property
from math import cos, hypot, pi, tau
from pathlib import Path

import numpy as np
from eval_route import ROOT, reference, report
from scipy.interpolate import CubicSpline
from sweep_route_lidar import configure
from tunnel_course import Course
from tunnel_visibility import fingerprint, trial

SOURCE = ROOT/"examples/scenes/two_wheels_switchbacks.kscene"
TARGET = SOURCE.with_name("two_wheels_transfer.kscene")
SEEDS = (60113, 60121, 60127)
SECONDS = 80


def distance(points):
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]


class Transfer(Course):
    """Parametrize a new closed curve by distance, independent of traversal direction."""
    anchors = np.array([
        (0., -4.2), (3.2, -4.2), (5.35, -3.5), (5.75, -1.7), (4.75, -.1),
        (2.65, .12), (1.4, 1.55), (2.05, 3.1), (4.15, 3.65), (5.5, 5.05),
        (5.05, 6.65), (3.25, 7.1), (.8, 6.50), (-1.8, 6.95), (-4.25, 6.9),
        (-5.6, 5.65), (-5.55, 3.8), (-4.2, 2.7), (-2.9, 1.7), (-2.9, .15),
        (-4.4, -1.), (-5.63, -2.25), (-5., -3.85), (-3., -4.45), (0., -4.2)
    ])

    @cached_property
    def spline(self):
        knots = distance(self.anchors)
        curve = CubicSpline(knots, self.anchors, bc_type="periodic")
        points = curve(np.linspace(0., knots[-1], 8193))
        return CubicSpline(distance(points), points, bc_type="periodic")

    @property
    def period(self):
        return self.spline.x[-1]

    def sample(self, phase):
        s = self.period*(self.direction*phase/tau % 1.)
        x, z = self.spline(s)
        u, v = self.spline(s, 1)*self.direction
        a, b = self.spline(s, 2)
        norm = hypot(u, v)
        return x, z, u/norm, v/norm, (u*b-v*a)/norm**3, 1.

    def half_width(self, phase):
        p = self.direction*phase/tau % 1.
        nearest = min(abs(p-c) for c in (.14, .27, .51, .77, .87))
        return .49 + .14*(1-cos(pi*min(1., nearest/.066)))

    def cover(self, phase):
        p = self.direction*phase/tau % 1.
        d = min(abs(p-.27), abs(p-.77))*self.period
        return d < 1.95, d > 1.66, 2*self.half_width(phase)


def scene(course):
    text = course.scene(.06, 4., 144, 9)
    if text.count("noise 1 seed 700\n") != 2 or text.count("accuracy_mm 0 accuracy_pct") != 1:
        raise ValueError("Check the IMU and lidar presets in the base scene")
    return (text.replace("noise 1 seed 700\n", f"noise 1 seed {SEEDS[0]}\n")
            .replace("accuracy_mm 0 accuracy_pct", "accuracy_mm 150 accuracy_pct"))


def components():
    yield TARGET, scene(Transfer()).encode()
    for suffix in (".graph.json", ".graph/balance.py", ".graph/fusion.py", ".graph/pilot.py"):
        yield Path(str(TARGET)+suffix), Path(str(SOURCE)+suffix).read_bytes()


def check_example(create):
    for path, data in components():
        if create and not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as f:
                f.write(data)
        if path.read_bytes() != data:
            raise ValueError(f"Different scene or controller in {path}")


def identity(binary):
    h = hashlib.sha256(fingerprint(binary).encode())
    for path, _ in components():
        h.update(path.read_bytes())
    weights = runpy.run_path(str(TARGET)+".graph/pilot.py")["KINETICA_WEIGHT_ID"]
    return {"controller_sha256": h.hexdigest(), "weights": weights}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"outputs/route/tunnel/transfer")
    parser.add_argument("--binary", type=Path, default=ROOT/"build/slalom-release/ke_slalom_eval")
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--create", action="store_true", help="Create missing example files")
    args = parser.parse_args()
    check_example(args.create)
    out = args.out
    out.mkdir(exist_ok=True, parents=True)
    refs, cases = {}, []
    before = identity(args.binary)
    for name, direction in (("forward", 1), ("reverse", -1)):
        layout = Transfer(direction=direction)
        refs[name] = reference(layout.sample)
        for rays, fov, step in ((17, 144, 9), (61, 180, 3)):
            path = out/f"{name}-{rays}.kscene"
            text, _ = configure(scene(layout), fov, step)
            path.write_text(text.replace('"../models/', f'"{ROOT}/examples/models/'))
            for gap in ((0, 2) if rays == 17 else (0,)):
                for seed in SEEDS:
                    cases.append((name, path, rays, fov, gap, seed))

    def evaluate(case):
        name, path, rays, fov, gap, seed = case
        error = {"start_s": 13., "blackout_s": gap} if gap else {}
        run = trial(args.binary, path, "history5", seed, error, SECONDS, physical_grid=True)
        row = dict(direction=name, rays=rays, fov=fov, gap_s=gap, **report(run, refs[name]))
        log = out/f"{name}-{rays}-{gap}-{seed}.json"
        log.write_text(json.dumps(dict(**run, **before, result=row)))
        print(name, rays, gap, seed, row["passed"], row["lap_s"], row["p95_cm"], row["collision"], flush=True)
        return row

    print(before, flush=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(evaluate, cases))
    check_example(False)
    if before != identity(args.binary):
        raise RuntimeError("Inputs changed during the experiment")
    with (out/"results.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
