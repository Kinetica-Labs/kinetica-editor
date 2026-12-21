"""Race near-goal controllers with frozen steering weights, then run a separate paired final."""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
import random
import runpy
import statistics

import train_slalom_coverage as bench

OUT = bench.OUT
NODE = runpy.run_path(str(bench.rec.FOLDER / "student.py"))
TUNE = {c["seed"]: c for c in bench.held_out(40000, 2)}
FINAL = {c["seed"]: c for c in bench.held_out(50000, 8)}
WEIGHTS = bench.rec.FOLDER / "coverage-512.json"
INITIAL = {
    "base": NODE["DEFAULT_APPROACH"],
    "quiet": (1.2, .6, 2.8, .30, .022, .045, .095),
    "brake": (1.65, 1.0, 3., .34, .014, .031, .060),
    "quick": (1.85, .45, 3.6, .38, .014, .036, .040),
    "gentle": (.90, .40, 2., .45, .018, .055, .130),
}


def write(name, data):
    (OUT / f"{name}.json").write_text(json.dumps(data, indent=2) + "\n")


def pack(name, params, network):
    settings = NODE["approach_settings"](params)
    if name == "base":
        assert settings == NODE["DEFAULT_APPROACH"]
        return WEIGHTS
    path = OUT / f"dock-{name}.json"
    path.write_text(json.dumps([*network, settings], separators=(",", ":")) + "\n")
    return path


def offspring(first, second):
    rng = random.Random(613)
    children = {}
    for idx in range(3):
        values = [round(rng.choice((a, b)) * rng.uniform(.88, 1.12), 5)
                  for a, b in zip(first, second)]
        values[5] = max(values[5], values[4]+.006)
        children[f"child{idx+1}"] = NODE["approach_settings"](values)
    return children


def rank(rows):
    # The same order as the previous study, with hold time to split equal timeouts.
    return (*bench.rec.rank(rows, TUNE), -sum(r["best_hold_s"] for r in rows))


def compare(left, right):
    a, b = [{r["seed"]: r for r in rows} for rows in (left, right)]
    if set(a) != set(b) or not a or len(a) != len(left) or len(b) != len(right):
        raise ValueError("Paired runs must have the same distinct seeds")
    counts = Counter()
    diffs = []
    for k, run in a.items():
        faster = run["time_s"]-b[k]["time_s"]
        u, v = run["status"] == "finish", b[k]["status"] == "finish"
        if u and v:
            diffs.append(faster)
        counts[("both" if v else "base_only") if u else ("rival_only" if v else "neither")] += 1
    x, y = counts["base_only"], counts["rival_only"]
    p = min(1., 2*sum(math.comb(x+y, i) for i in range(min(x, y)+1))/2**(x+y))
    return dict(pairs={k: counts[k] for k in ("both", "base_only", "rival_only", "neither")},
                p_exact=p, median_saved_s=statistics.median(diffs) if diffs else None)


def tournament(jobs):
    OUT.mkdir(parents=True, exist_ok=True)
    raw = WEIGHTS.read_bytes()
    network = json.loads(raw)
    assert len(network) == 2 and network[0] == NODE["DIRECT"]
    settings = dict(INITIAL)
    models = {k: pack(k, p, network) for k, p in settings.items()}
    runs = bench.evaluate("dock-round1", TUNE, models, jobs)
    parents = sorted(runs, key=lambda k: rank(runs[k]))[:2]
    print("Parents", parents, flush=True)
    children = offspring(*(settings[k] for k in parents))
    settings.update(children)
    extra = {k: pack(k, p, network) for k, p in children.items()}
    models.update(extra)
    runs.update(bench.evaluate("dock-round2", TUNE, extra, jobs))
    ranking = sorted(runs, key=lambda k: rank(runs[k]))
    # Even if the incumbent wins the heats, compare it to the best challenger.
    rival = next(k for k in ranking if k != "base")
    lock = dict(sha256=hashlib.sha256(raw).hexdigest(), parents=parents, parameters=settings,
                challenger=rival, ranking={k: rank(runs[k]) for k in ranking},
                challenger_sha256=hashlib.sha256(models[rival].read_bytes()).hexdigest())
    write("dock-choice", lock)
    run_final(jobs)


def run_final(jobs):
    lock = json.loads((OUT/"dock-choice.json").read_bytes())
    rival = lock["challenger"]
    if rival not in (*INITIAL, "child1", "child2", "child3") or rival == "base":
        raise ValueError("Unexpected finalist")
    models = {"base": WEIGHTS, rival: OUT/f"dock-{rival}.json"}

    def verify():
        for name, field in (("base", "sha256"), (rival, "challenger_sha256")):
            if hashlib.sha256(models[name].read_bytes()).hexdigest() != lock[field]:
                raise ValueError("Finalist changed after selection")

    verify()
    print("Locked", rival, flush=True)
    result = bench.evaluate("dock-final", FINAL, models, jobs)
    verify()
    outcome = compare(result["base"], result[rival])
    print(outcome)
    write("dock-pairs", outcome)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--resume-final", action="store_true")
    args = parser.parse_args()
    if args.jobs <= 0:
        parser.error("Positive job count required")
    os.environ.update(KE_PHYSICS_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    (run_final if args.resume_final else tournament)(args.jobs)
