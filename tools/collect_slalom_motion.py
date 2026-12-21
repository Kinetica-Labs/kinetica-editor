"""Collect contiguous observations and independent future labels on disjoint physical courses."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import os
import subprocess

import train_slalom_coverage as bench

OUT = bench.OUT.parent / "motion"
MODEL = bench.rec.FOLDER / "coverage-512.json"
LEVELS = (3, 10, 20, 35)


def split(name):
    if name == "fit":
        return list(bench.held_out(60000, 8))
    if name == "calibrate":
        return list(bench.held_out(61000, 2))
    if name == "test":
        return list(bench.held_out(62000, 4))
    if name == "noise":
        return [dict(c, cm=cm) for c in bench.held_out(63000, 2) for cm in LEVELS]
    raise ValueError(name)


def stem(c):
    return f"{c['seed']}-{c['cm']}"


def fingerprint():
    h = hashlib.sha256(MODEL.read_bytes())
    for name in ("balance", "fusion", "localize", "student"):
        h.update((bench.rec.FOLDER/(name+".py")).read_bytes())
    h.update(bench.rec.SCENE.with_suffix(".kscene.graph.json").read_bytes())
    h.update(bench.RUNNER.read_bytes())
    return h.hexdigest()


def collect(c, version):
    import numpy as np
    scene = bench.rec.scene(c["seed"], c)
    path = OUT / (stem(c)+".kscene")
    dest = path.with_suffix(".npz")
    if dest.exists():
        with np.load(dest, allow_pickle=False) as f:
            if str(f["version"]) != version or path.read_text() != scene:
                raise ValueError(f"Changed experiment. Use a fresh output directory for {dest}")
            return json.loads(str(f["report"]))
    path.write_text(scene)
    cmd = [bench.RUNNER, str(c["seed"]), "--metrics", "--motion", "--course", path, "--recovery", MODEL]
    lines = subprocess.check_output(cmd, timeout=210).splitlines()
    metrics = json.loads(lines.pop())
    rows = [json.loads(line) for line in lines]
    if (not rows or abs(metrics["frame_dt"]*60-1) > 1e-6
            or any(r["frame"] != i for i, r in enumerate(rows, 121))
            or abs(rows[-1]["frame"]*metrics["frame_dt"]-metrics["time_s"]) > 1e-5):
        raise ValueError("Missing frames or wrong sample rate")
    obs = np.array([r["observed"] for r in rows])
    ref = np.array([r["reference"] for r in rows])
    if (not np.isfinite(obs).all() or not np.isfinite(ref).all()
            or abs(np.linalg.norm(obs[-1,4:6]-ref[-1,:2])-metrics["error_m"]) > 1.e-5):
        raise ValueError("Invalid observations or pose reference")
    report = dict(seed=c["seed"], cm=c["cm"], **metrics)
    tmp = dest.with_suffix(".tmp")
    with tmp.open("wb") as file:
        np.savez_compressed(file, observed=obs, reference=ref, report=json.dumps(report), version=version)
    tmp.replace(dest)
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    os.environ.update(KE_PHYSICS_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    OUT.mkdir(exist_ok=True, parents=True)
    version = fingerprint()
    with ThreadPoolExecutor(args.jobs) as pool:
        for phase in ("fit", "calibrate", "test", "noise"):
            tasks = [pool.submit(collect, c, version) for c in split(phase)]
            rows = []
            for t in as_completed(tasks):
                rows.append(t.result())
                if len(rows) % 8 == 0:
                    print(phase, len(rows), "/", len(tasks), flush=True)
            rows.sort(key=lambda r: (r["seed"],r["cm"]))
            (OUT/(phase+".json")).write_text(json.dumps(rows, indent=2)+"\n")


if __name__ == "__main__":
    main()
