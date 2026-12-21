"""Sweep only GNSS horizontal CEP on fixed slalom courses with the frozen driver."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from statistics import median
import subprocess

from eval_temporal_lidar import ROOT, RUNNER


def trial(case):
    scene, seed, cm = case
    args = [RUNNER, str(seed), "--brain", "--course", scene, "--goal-only", "--metrics", "--track"]
    row = json.loads(subprocess.check_output(args, text=True, timeout=240))
    row.update(scene=scene.stem, seed=seed, cep_cm=cm)
    scene.with_name(f"{scene.stem}-{seed}.json").write_text(json.dumps(row)+"\n")
    row.pop("track_frame_mm_mrad")
    print(scene.stem, seed, row["status"], row["gates"], round(row["error_m"], 3), flush=True)
    return row


def run(scenes, seeds, levels, out, jobs):
    out.mkdir(exist_ok=True, parents=True)
    cases = []
    for cm in levels:
        for scene in scenes:
            raw = scene.read_text()
            key = " h_acc_m 0.03 "
            if raw.count(key) != 1 or "gnss noise 1 " not in raw:
                raise ValueError(f"Expected one noisy 3 cm receiver in {scene}")
            dest = out/f"{scene.stem}-{cm}cm.kscene"
            dest.write_text(raw.replace(key, f" h_acc_m {cm/100:g} "))
            cases.extend((dest, seed, cm) for seed in seeds)
    with ThreadPoolExecutor(jobs) as workers:
        rows = list(workers.map(trial, cases))
    (out/"summary.json").write_text(json.dumps(rows, indent=2)+"\n")
    print("CEP(cm) runs gates3 finishes falls collisions median_GNSS_RMSE(m) median_EKF_RMSE(m)")
    for cm in levels:
        group = [r for r in rows if r["cep_cm"] == cm]
        print(cm, len(group), sum(r["gates"] == 3 for r in group),
              *(sum(r["status"] == k for r in group) for k in ("finish", "fall", "collision")),
              *(round(median(r[k] for r in group), 3) for k in ("gnss_rmse_m", "position_rmse_m")))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("scenes", nargs="+", type=Path)
    cli.add_argument("--seeds", nargs="+", type=int, default=[700, 51349])
    cli.add_argument("--levels", nargs="+", type=int, default=[3, 10, 20, 50])
    cli.add_argument("--jobs", type=int, default=4)
    cli.add_argument("--out", type=Path, default=ROOT/"build/brain-check/gnss")
    args = cli.parse_args()
    run(args.scenes, args.seeds, args.levels, args.out, args.jobs)
