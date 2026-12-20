"""Replay common final misses after changing only the GNSS accuracy of the baseline."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import subprocess

import compete_slalom_approach as duel


def replay(source, cm):
    seed = source["seed"]
    original = duel.FINAL[seed]
    config = dict(original, cm=cm)
    before = (duel.OUT/f"{seed}.kscene").read_text()
    scene = duel.bench.rec.scene(seed, config)
    if before.replace(f"h_acc_m {original['cm']/100:g} ", f"h_acc_m {cm/100:g} ") != scene:
        raise ValueError("More than the GNSS accuracy changed")
    path = duel.OUT/f"check-fix-{seed}-{cm}.kscene"
    path.write_text(scene)
    args = [duel.bench.RUNNER, str(seed), "--course", path, "--recovery", duel.WEIGHTS,
            "--metrics", "--trace"]
    lines = subprocess.check_output(args, text=True, timeout=180).splitlines()
    last, metrics = map(json.loads, lines[-2:])
    if cm == original["cm"] and any(v != source[k] for k, v in metrics.items()):
        raise ValueError(f"Could not reproduce the original run on {seed}")
    estimate = math.hypot(last["pos_x"]-last["goal"][0], last["pos_z"]-last["goal"][2])
    return dict(seed=seed, cm=cm, estimated_m=estimate, **metrics)


def main():
    os.environ.update(KE_PHYSICS_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    rows = json.loads((duel.OUT/"dock-final-scores.json").read_bytes())
    baseline = {r["seed"]: r for r in rows if r["model"] == "base"}
    rival = [r for r in rows if r["model"] != "base"]
    duel.compare(list(baseline.values()), rival)
    if set(baseline) != set(duel.FINAL) or len(rows) != 2*len(duel.FINAL):
        raise ValueError("Incomplete final")
    cases = sorted(set(baseline)-{r["seed"] for r in rows if r["status"] == "finish"})
    with ThreadPoolExecutor(6) as pool:
        tasks = [pool.submit(replay, baseline[s], cm) for s in cases
                 for cm in (duel.FINAL[s]["cm"], 3)]
        results = [task.result() for task in tasks]
    duel.write("dock-check", results)
    for r in results:
        print(r["seed"], r["cm"], r["status"], r["gates"], r["error_m"], r["estimated_m"])


if __name__ == "__main__":
    main()
