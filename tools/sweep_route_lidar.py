"""Change the physical ray pattern in the empty corridor, keeping the pilot fixed."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import re
import subprocess

import numpy as np
from eval_route import ROOT, SCENE, chicane, chicane_scene, reference, report

COURSE = SCENE.with_name("two_wheels_corridor.kscene")


def configure(text, fov, step):
    if not 0 < fov <= 360 or step < 1 or fov % step:
        raise ValueError("Expected a whole number of angular intervals")
    rays = fov//step + (fov < 360)
    spec = f"spec rays_h {rays} fov_h_deg {fov} rays_v 1"
    scene, count = re.subn(r"spec rays_h \d+ fov_h_deg [\d.]+ rays_v 1", spec, text)
    if count != 1:
        raise ValueError("Expected exactly one planar scanner")
    return scene, rays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT/"build/slalom-release/ke_slalom_eval")
    parser.add_argument("--out", type=Path, default=ROOT/"outputs/route/lidar-sweep")
    parser.add_argument("--chicane", action="store_true", help="Use the 24.32 m track with an S bend")
    parser.add_argument("--fovs", nargs="*", type=int, default=[360, 270, 210, 180, 150, 120, 90])
    parser.add_argument("--fov-step", type=int, default=1, help="Ray spacing in degrees for --fovs and sensor loss")
    parser.add_argument("--loss", nargs="*", type=int, default=[], help="Independent missing ray percentages at --sector")
    parser.add_argument("--blackouts", nargs="*", type=float, default=[], help="Seconds without returns at t=8 s at --sector")
    parser.add_argument("--sector", type=int, default=180)
    parser.add_argument("--steps", nargs="*", type=int, default=[1, 2, 3, 4, 5, 6, 10])
    parser.add_argument("--seeds", nargs="+", type=int, default=[700])
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--seconds", type=int)
    args = parser.parse_args()
    if args.seconds is None:
        args.seconds = 44 if args.chicane else 27
    if any(not 0 <= p <= 100 for p in args.loss) or any(not 0 < t < float("inf") for t in args.blackouts):
        parser.error("Loss must be 0..100 percent and blackout durations must be positive and finite")
    source = COURSE.read_text(encoding="utf-8").replace('"../models/', f'"{ROOT}/examples/models/')
    track = None
    if args.chicane:
        source = chicane_scene(source)
        track = reference(chicane)
    args.out.mkdir(parents=True, exist_ok=True)

    def run(job):
        seed, fov, step, loss, outage = job
        text, rays = configure(source, fov, step)
        suffix = f"-loss{loss}" if loss else f"-blind{outage}" if outage else ""
        path = args.out/f"{seed}-{fov}-{step}{suffix}.kscene"
        path.write_text(text, encoding="utf-8")
        cmd = [args.binary, "--corridor", str(seed), path, str(args.seconds), "trained", "0"]
        env = os.environ.copy()
        env.pop("KE_ROUTE_SCAN_FAULT", None)
        fault = dict(seed=seed, loss=loss/100, blackout_s=outage) if loss or outage else None
        if fault:
            env["KE_ROUTE_SCAN_FAULT"] = json.dumps(fault)
        result = json.loads(subprocess.check_output(cmd, env=env))
        if result.get("scan_fault") != fault:
            raise RuntimeError("Scan fault was not configured. Rebuild ke_slalom_eval.")
        path.with_suffix(".json").write_text(json.dumps(result))
        rows = np.asarray(result["track"], dtype=float)
        # Missing estimates older than 0.5 s trigger exact zero on both trained outputs.
        active = rows[rows[:, 0] >= 1.5]
        stopped = np.count_nonzero((active[:, 4] == 0.) & (active[:, 5] == 0.))
        metrics = report(result, track)
        record = dict(chicane=args.chicane, fov=fov, step=step, rays=rays, loss_pct=loss, blackout_s=outage,
                      no_command_s=round(.1*stopped, 1), **metrics)
        print(seed, fov, step, rays, loss, outage, metrics["lap_s"], metrics["p95_cm"], metrics["max_cm"],
              record["no_command_s"], metrics["passed"], flush=True)
        return record

    fields = [(f, args.fov_step, 0, 0.) for f in args.fovs] + [(args.sector, s, 0, 0.) for s in args.steps]
    fields += [(args.sector, args.fov_step, p, 0.) for p in args.loss]
    fields += [(args.sector, args.fov_step, 0, t) for t in args.blackouts]
    jobs = [(seed, *field) for seed in args.seeds for field in dict.fromkeys(fields)]
    with ThreadPoolExecutor(args.jobs) as pool, (args.out/"results.csv").open("w") as csvfile:
        writer = None
        for row in pool.map(run, jobs):
            if writer is None:
                writer = csv.DictWriter(csvfile, list(row))
                writer.writeheader()
            writer.writerow(row)
            csvfile.flush()


if __name__ == "__main__":
    main()
