"""Exercise the saved two-wheel policy on Box3D with randomized starts and impulses."""
import argparse
import csv
import json
import math
from pathlib import Path
from random import Random
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial import cKDTree
from route_guide import ROOT, SCENE, sample, walls


def chicane(t):
    """Alternate lidar test with an S bend, a long straight and two U-turns."""
    radius, length = 1.25, 8.
    p = (2*length+math.tau*radius)*(t/math.tau % 1.)
    if p < length:
        a = math.tau*p/length
        z = -radius+.9*(.50*math.sin(a)-.25*math.sin(2*a))
        slope = .9*math.tau/length*(math.cos(a)-math.cos(2*a))/2
        norm = math.hypot(1., slope)
        return p-length/2, z, 1/norm, slope/norm, 0., 0.
    p -= length
    if p < math.pi*radius:
        a = p/radius
        return length/2+radius*math.sin(a), -radius*math.cos(a), math.cos(a), math.sin(a), 0., 0.
    p -= math.pi*radius
    if p < length:
        return length/2-p, radius, -1., 0., 0., 0.
    a = (p-length)/radius
    return -length/2-radius*math.sin(a), radius*math.cos(a), -math.cos(a), -math.sin(a), 0., 0.


def pose(scene, phase, offset, angle, curve=sample):
    x, z, ux, uz, _, _ = curve(phase)
    yaw = math.atan2(uz, ux) + math.radians(angle)
    for obj, side in ((2, 0), (3, -.25), (4, .25)):
        px = x - offset*uz - math.sin(yaw)*side
        pz = z + offset*ux + math.cos(yaw)*side
        where = (f"position {px:.8f} {.3 if side else .66} {pz:.8f} "
                 f"rotation {90 if side else 0} {-math.degrees(yaw):.8f} 0")
        pattern = rf"(object id {obj} .*\n +shape [^\n]+ )position .*? color"
        scene, count = re.subn(pattern, rf"\g<1>{where} color", scene)
        if count != 1:
            raise ValueError(f"missing body {obj}")
    return scene


# Independent referee: a dense reference polyline and the physics axle, never the EKF.
def reference(curve):
    points = np.array([curve(i*math.tau/8192)[:4] for i in range(8192)])
    length = np.linalg.norm(np.diff(points[:, :2], axis=0, append=points[:1, :2]), axis=1).sum()
    return points, cKDTree(points[:, :2]), length


REFERENCE, INDEX, LENGTH = reference(sample)


def measure(run, track=None):
    points, index, _ = track or (REFERENCE, INDEX, LENGTH)
    rows = np.asarray(run["track"], dtype=float)
    time, x, z, yaw = rows[:, :4].T
    error, ix = index.query(rows[:, 1:3])
    ux, uz = points[ix, 2:].T
    heading = np.degrees(np.arccos(np.clip(ux*np.cos(yaw)+uz*np.sin(yaw), -1, 1)))
    laps = np.unwrap(ix*math.tau/len(points))/math.tau
    progress = np.cumsum(np.r_[0, np.diff(x)*ux[:-1]+np.diff(z)*uz[:-1]])
    return time, error, heading, laps, progress


def report(run, track=None):
    t, d, heading, laps, progress = measure(run, track)
    length = LENGTH if track is None else track[2]
    # Count acquisition only when the axle tracks in the required direction for one second.
    aligned = (d <= .12) & (heading <= 15)
    def acquire(start):
        for i in range(len(t)-10):
            if t[i] >= start and aligned[i:i+11].all() and progress[i+10]-progress[i] > .15:
                return i
        return None

    first = acquire(0)
    recover = None
    peak_m = None
    anchor = first
    if run["shove"]:
        peak = np.flatnonzero((t >= 10) & (t < 11.5))
        worst = peak[np.argmax(d[peak])] if len(peak) else None
        if worst is not None:
            peak_m = d[worst]
        if peak_m is not None and peak_m > .12:
            anchor = acquire(t[worst])
            if anchor is not None:
                recover = round(t[anchor]-10, 2)
    ok = first is not None
    if run["shove"]:
        ok = ok and t[first] <= 9 and peak_m is not None and (peak_m <= .12 or recover is not None)
    i = 0 if anchor is None else anchor
    p95 = np.percentile(d[i:], 95)
    good = np.mean(aligned[i:])
    net = laps[-1]-laps[i]
    finish = np.flatnonzero(laps[i:] >= laps[i]+1.)
    duration = t[i+finish[0]]-t[i] if len(finish) and anchor is not None else None
    return dict(seed=run["seed"], mode=run["mode"], shove=run["shove"],
                start_m=round(d[0], 3), start_deg=round(heading[0], 1),
                joined_s=round(t[first], 2) if first is not None else None,
                shove_peak_cm=round(100*peak_m, 2) if peak_m is not None else None,
                recovered_s=recover, rms_cm=round(100*np.mean(d[i:]**2)**.5, 2),
                p95_cm=round(100*p95, 2), max_cm=round(100*max(d[i:]), 2),
                p95_deg=round(np.percentile(heading[i:], 95), 2),
                aligned_pct=round(100*good, 1), laps=round(net, 3),
                lap_s=round(duration, 2) if duration else None,
                mean_mps=round(length/duration, 3) if duration else None,
                tilt_deg=round(math.degrees(run["peak_tilt"]), 1),
                collision=run.get("collision"),
                passed=bool(ok and net >= 1 and good >= .95 and run["peak_tilt"] < .85
                            and not run.get("collision", False)))


def chicane_scene(scene):
    robot, marker, _ = scene.partition('entity "Траектория')
    if not marker:
        raise ValueError("Missing boundary between robot and track")
    return pose(robot, 0., -.12, 10, chicane) + "".join(walls(100, chicane))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT/"build/slalom-release/ke_slalom_eval")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--corridor", action="store_true")
    checks = parser.add_mutually_exclusive_group()
    checks.add_argument("--chicane", action="store_true", help="Single 24.32 m alternate lidar trial")
    checks.add_argument("--fresh", action="store_true", help="Three additional corridor poses, seeds 6031-6033")
    parser.add_argument("--cases", type=int, default=10)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--seconds", type=int, default=62)
    parser.add_argument("--seed", type=int, default=2100)
    args = parser.parse_args()
    if args.chicane or args.fresh:
        args.corridor = True
        args.cases = 0
    if not args.out:
        folder = "lidar" if args.corridor else "eval"
        if args.chicane or args.fresh:
            folder = "chicane" if args.chicane else "fresh"
        args.out = ROOT/"outputs/route"/folder
    args.out.mkdir(parents=True, exist_ok=True)
    scene = (SCENE.with_name("two_wheels_corridor.kscene") if args.corridor else SCENE).read_text()
    runs = [(700, mode, 0., scene) for mode in ("trained", "zero", "random")]
    track = None
    if args.chicane:
        runs = [(3156, "trained", 0., chicane_scene(scene))]
        track = reference(chicane)
    if args.fresh:
        runs = []
        for seed in (6031, 6032, 6033):
            rng = Random(seed)
            start = pose(scene, rng.random()*math.tau, rng.uniform(-.25,.25), rng.uniform(-24,24))
            runs.append((seed, "trained", 0., start))
    for i in range(args.cases):
        rng = Random(args.seed+i)
        phase = rng.random()*math.tau
        offset = rng.uniform(.3, .95)*rng.choice([-1, 1])
        angle = 179 if i == 0 else rng.uniform(-180, 180)
        if args.corridor:
            # The symmetric walls alone cannot distinguish forward from reverse.
            offset, angle = offset*.29, rng.uniform(-28, 28)
        runs.append((args.seed+i, "trained", 0., pose(scene, phase, offset, angle)))
    if not args.corridor:
        for i, speed in enumerate((1.48, -1.35, 2., -2.)):
            runs.append((900+i, "trained", speed, pose(scene, 0., 0., 0.)))

    def trial(case):
        seed, mode, shove, source = case
        name = args.out/f"{seed}-{mode}"
        course = name.with_suffix(".kscene")
        course.write_text(source.replace('"../models/', f'"{ROOT}/examples/models/'))
        cmd = [args.binary, "--corridor" if args.corridor else "--route",
               str(seed), course, str(args.seconds), mode, str(shove)]
        run = json.loads(subprocess.check_output(cmd))
        name.with_suffix(".json").write_text(json.dumps(run))
        result = report(run, track)
        print(seed, mode, *list(result.values())[3:], flush=True)
        return result

    with ThreadPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(trial, runs))
    with (args.out/"results.csv").open("w") as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
