"""Measure one lidar impairment at a time in closed-loop Box3D tunnel trials."""
import argparse
import hashlib
import json
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from eval_route import ROOT, reference, report
from eval_tunnel import CASES
from tunnel_course import Clover, Switchbacks

DRIVERS = {"geometry": ["--geometry"], "history5": [], "history1": ["--single-scan"],
           "brake": ["--brake-only"]}
FAULTS = {
    "clean": {},
    "fov150": {"sector_deg": 150},
    "fov120": {"sector_deg": 120},
    "fov90": {"sector_deg": 90},
    "fov60": {"sector_deg": 60},
    "fov30": {"sector_deg": 30},
    "negative": {"sector_deg": 120, "centre_deg": -30},
    "positive": {"sector_deg": 120, "centre_deg": 30},
    "rays31": {"stride": 2},
    "rays15": {"stride": 4},
    "rays15narrow": {"sector_deg": 126, "stride": 3},
    "rays7": {"stride": 10},
    "drop25": {"loss": .25},
    "drop50": {"loss": .5},
    "drop75": {"loss": .75},
    "noise5": {"sigma_m": .05},
    "gap300": {"blackout_s": .3, "start_s": 8.},
    "gap800": {"blackout_s": .8, "start_s": 8.},
    "gap2000": {"blackout_s": 2., "start_s": 8.},
}
DEFAULT_FAULTS = list(FAULTS)
FAULTS.update({f"noise{cm}": {"sigma_m": cm/100} for cm in (2, 10, 15, 20, 30, 40)})
FAULTS.update({f"fov{deg}": {"sector_deg": deg} for deg in (156, 144, 138, 132, 126)})
FAULTS.update({f"rays{2*(30//s)+1}": {"stride": s} for s in (3, 5, 6)})
FAULTS.update({f"blind{ms}": {"blackout_s": 2., "start_s": ms/1000}
               for ms in (3600, 6000, 10500, 14200, 17100)})
FAULTS.update({
    "mixed_sparse_noise": {"stride": 3, "sigma_m": .15},
    "mixed_sector_noise": {"sector_deg": 144, "sigma_m": .15},
    "mixed_sparse_sector": {"stride": 3, "sector_deg": 144},
    "mixed_all": {"stride": 3, "sector_deg": 144, "sigma_m": .15},
})
COURSES = {name: (layout, offset, angle, seed) for name, layout, offset, angle, seed in CASES}
COURSES["clover"] = (Clover(), -.08, -6., 1907)
COURSES["switchbacks"] = (Switchbacks(), .06, 4., 4217)


def fingerprint(binary):
    scenes = ROOT/"examples/scenes"
    files = [binary, Path(__file__).with_name("route_scan_fault.py"),
             scenes/"two_wheels_duel.kscene.graph/geometry.py", scenes/"two_wheels_tunnel.kscene.graph.json"]
    for graph, names in (("brain", ("fusion.py", "balance.py")),
                         ("route", ("drive.py", "steering.py", "policy.py", "model_course.json"))):
        files.extend(scenes/f"two_wheels_{graph}.kscene.graph"/name for name in names)
    files.extend(sorted(p for p in (scenes/"two_wheels_tunnel.kscene.graph").iterdir() if p.is_file()))
    h = hashlib.sha256()
    for path in files:
        h.update(path.read_bytes())
    return h.hexdigest()


def trial(binary, path, driver, seed, fault, seconds, *, physical_grid=False):
    if physical_grid and driver != "history5":
        raise ValueError("The calibrated physical grid requires the five-scan pilot")
    config = dict(seed=seed, **(FAULTS[fault] if isinstance(fault, str) else fault))
    env = {k: v for k, v in os.environ.items() if not k.startswith("KE_ROUTE_")}
    env["KE_ROUTE_SCAN_FAULT"] = json.dumps(config)
    flags = ["--switchbacks"] if physical_grid else DRIVERS[driver]
    cmd = [binary, "--tunnel", *flags, str(seed), path, str(seconds), "trained", "0"]
    run = json.loads(subprocess.check_output(cmd, env=env))
    expected = ("geometry", None) if driver == "geometry" else ("mlp", 1 if driver == "history1" else 5)
    if ((run["controller"], run.get("history")) != expected or run["seed"] != seed
            or run.get("physical_grid", False) != physical_grid
            or run.get("brake_only", False) != (driver == "brake")
            or run["scan_fault"] != config or run["mode"] != "trained"
            or (run["peak_tilt"] <= .85 and abs(run["track"][-1][0] - seconds) > .01)):
        raise ValueError(f"Unexpected trial data for {driver}, {seed}, {fault}")
    return run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=ROOT/"build/slalom-release/ke_slalom_eval")
    parser.add_argument("--courses", nargs="+", choices=COURSES, default=["tight", "demo", "clover"])
    parser.add_argument("--faults", nargs="+", choices=FAULTS, default=DEFAULT_FAULTS)
    parser.add_argument("--drivers", nargs="+", choices=DRIVERS, default=["geometry", "history5", "history1"])
    parser.add_argument("--seeds", type=int, nargs="+", default=[1907, 718, 2011])
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    if any(len(set(v)) != len(v) for v in (args.seeds, args.faults, args.courses, args.drivers)):
        parser.error("Repeated axis value")
    if not (1 <= args.seconds <= 180 and args.jobs > 0 and all(0 <= s <= 2147483647 for s in args.seeds)):
        parser.error("Invalid duration, concurrency or seed")
    if any(FAULTS[f].get("start_s", 0) + FAULTS[f].get("blackout_s", 0) >= args.seconds
           for f in args.faults):
        parser.error("Include time after each blackout")
    out = args.out
    logs = out/"trials"
    logs.mkdir(exist_ok=True, parents=True)
    refs = {}
    for name in args.courses:
        layout, offset, angle, _ = COURSES[name]
        scene = layout.scene(offset, angle).replace('"../models/', f'"{ROOT}/examples/models/')
        (out/f"{name}.kscene").write_text(scene)
        refs[name] = reference(layout.sample)
    source = fingerprint(args.binary)
    tasks = [(name, seed, fault, driver) for seed in args.seeds for fault in args.faults
             for name in args.courses for driver in args.drivers]

    def evaluate(task):
        name, seed, fault, driver = task
        path = out/f"{name}.kscene"
        log = logs/f"{name}-{seed}-{fault}-{driver}.json"
        meta = {"source": source, "scene": hashlib.sha256(path.read_bytes()).hexdigest(),
                "seconds": args.seconds, "driver": driver, "fault": FAULTS[fault], "seed": seed}
        if log.exists():
            run = json.loads(log.read_text())
            if run.get("setup") != meta:
                raise ValueError(f"Different setup in {log}, use a fresh output directory")
        else:
            run = trial(args.binary, path, driver, seed, fault, args.seconds)
            run["setup"] = meta
            tmp = log.with_suffix(".tmp")
            tmp.write_text(json.dumps(run))
            tmp.replace(log)
        result = report(run, refs[name])
        print(*task, result["passed"], result["lap_s"], result["p95_cm"], result["collision"], flush=True)
        return run

    with ThreadPoolExecutor(args.jobs) as pool:
        runs = dict(zip(tasks, pool.map(evaluate, tasks)))
    if source != fingerprint(args.binary):
        raise RuntimeError("Controller or evaluator changed during the experiment")
    from tunnel_visibility_report import export
    export(out, runs, refs, args.seeds, args.faults, args.drivers, FAULTS)


if __name__ == "__main__":
    main()
