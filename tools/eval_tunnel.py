"""Compare partial-scan drivers on independent Box3D tunnel layouts."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
from pathlib import Path
import subprocess

from eval_route import ROOT, reference, report
from tunnel_course import Course

# All geometry and pose changes are confined to the referee.
CASES = (
    ("demo", Course(), .08, 6., 700),
    ("left", Course(1.68, 6.7, 1.12, -.63, -1), -.09, -8., 718),
    ("narrow", Course(1.27, 5.4, .94, -.43), -.08, 9., 2011),
    ("long", Course(1.86, 7.3, 1.24, .73), .12, -10., 8409),
    ("tight", Course(1.16, 5.4, .88, .46, -1), .09, 5., 1907),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--binary", type=Path, default=ROOT/"build/slalom-release/ke_slalom_eval")
    parser.add_argument("--drivers", nargs="+", choices=["corridor","tunnel","mppi"], default=["tunnel"])
    parser.add_argument("--loss", type=int, nargs="+", default=[0])
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--mode", choices=["trained","zero","random"], default="trained")
    parser.add_argument("--case", choices=[case[0] for case in CASES])
    args = parser.parse_args()
    if any(not 0 <= p <= 100 for p in args.loss):
        parser.error("Loss must be 0..100 percent")
    if "mppi" in args.drivers and args.mode != "trained":
        parser.error("Only the student has switchable weights")
    args.out.mkdir(parents=True, exist_ok=True)
    tasks = []
    for name, layout, offset, angle, seed in CASES:
        if args.case and name != args.case:
            continue
        course = args.out/f"{name}.kscene"
        course.write_text(layout.scene(offset,angle).replace('"../models/',f'"{ROOT}/examples/models/'))
        reference_track = reference(layout.sample)
        for loss in args.loss:
            for driver in args.drivers:
                tasks.append((driver,course,layout.width,reference_track,seed,loss))

    def run(task):
        driver,path,width,track,seed,loss = task
        env = os.environ.copy()
        env.pop("KE_ROUTE_SCAN_FAULT",None)
        if loss:
            env["KE_ROUTE_SCAN_FAULT"] = json.dumps(dict(seed=seed,loss=loss/100))
        flags = ["--tunnel", "--teacher"] if driver == "mppi" else ["--"+driver]
        cmd = [args.binary, *flags, str(seed), path, "42", args.mode, "0"]
        result = json.loads(subprocess.check_output(cmd,env=env))
        if driver == "mppi" and result.get("controller") != "mppi":
            raise ValueError("Teacher not active")
        if loss and result.get("scan_fault",{}).get("loss") != loss/100:
            raise ValueError("Missing scan mask")
        (args.out/f"{path.stem}-{driver}-{loss}-{args.mode}.json").write_text(json.dumps(result))
        row = dict(course=path.stem,driver=driver,width=width,loss=loss,**report(result,track))
        print(path.stem,driver,loss,row["passed"],row["lap_s"],row["p95_cm"],row["collision"],flush=True)
        return row

    with ThreadPoolExecutor(args.jobs) as pool, (args.out/"results.csv").open("w") as f:
        writer = None
        for row in pool.map(run,tasks):
            if writer is None:
                writer = csv.DictWriter(f,list(row))
                writer.writeheader()
            writer.writerow(row)
            f.flush()


if __name__ == "__main__":
    main()
