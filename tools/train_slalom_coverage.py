"""Stratify physical slaloms, compress labels per course, and compare on fresh seeds."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
import hashlib
import itertools
import json
import os
import random
import subprocess
import time

from evolve_slalom import RUNNER as LOCAL_RUNNER
import train_slalom_recovery as rec

OUT = rec.OUT.parent / "coverage-512"
RUNNER = LOCAL_RUNNER.parent / "slalom-release" / LOCAL_RUNNER.name


def training_courses():
    """One geometry per combination of open sides and three 10 cm width bins."""
    rng = random.Random(1789)
    for side, pattern in enumerate(rec.PATTERNS):
        bins = list(itertools.product(range(4), repeat=3))
        rng.shuffle(bins)
        for i, widths in enumerate(bins):
            c = rec.condition(10000 + 100 * side + i, pattern)
            c["gaps"] = [(15500 + 1000*j + rng.randrange(1, 1000))/10000 for j in widths]
            yield c


def held_out(base, count):
    for side, pattern in enumerate(rec.PATTERNS):
        for i in range(count):
            # Two noise bands per pattern in validation, all four twice on test.
            index = side % 2 + 2*i if count == 2 else i
            yield rec.condition(base + side*100 + index, pattern)


TRAIN = {c["seed"]: c for c in training_courses()}
VALID = {c["seed"]: c for c in held_out(20000, 2)}
TEST = {c["seed"]: c for c in held_out(30000, 8)}


def course(c):
    path = OUT / f"{c['seed']}.kscene"
    text = rec.scene(c["seed"], c)
    if path.exists():
        if path.read_text() != text:
            raise ValueError(f"Refusing to reuse different geometry: {path}")
    else:
        path.write_text(text)
    return path


def rollout(seed, path, model, trace):
    if trace and (seed not in TRAIN or path != OUT / f"{seed}.kscene"):
        raise ValueError("Reserved courses cannot supply training labels")
    cmd = [RUNNER, str(seed), "--metrics", "--course", path]
    if model == "grid":
        cmd.append("--grid")
    elif model is None:
        cmd.append("--fused")
    else:
        cmd += ["--recovery", model]
    if trace:
        cmd.append("--trace")
    elif seed in TEST:
        cmd.append("--track")
    lines = subprocess.check_output(cmd, text=True, timeout=240).splitlines()
    return json.loads(lines.pop()), lines


def collect(seed, source, model, fingerprint):
    """Commit only the compact ring, label scores and metrics, never the full trace."""
    import numpy as np
    geometry = course(TRAIN[seed])
    path = OUT / source / f"{seed}.npz"
    if path.exists():
        with np.load(path, allow_pickle=False) as data:
            if str(data["fingerprint"]) != fingerprint:
                raise ValueError(f"Stale labels: {path}")
            return json.loads(str(data["report"]))
    stats, lines = rollout(seed, geometry, model, True)
    scans = rec.label_scans(lines)
    if not np.isfinite(scans).all():
        raise ValueError(f"Non-finite input on {seed}")
    row = dict(seed=seed, scans=len(scans), **stats)
    tmp = path.with_suffix(".tmp")
    with tmp.open("wb") as file:
        np.savez_compressed(file, samples=scans, report=json.dumps(row), fingerprint=fingerprint)
    tmp.replace(path)
    return row


def source_model(source):
    if source not in ("teacher", "demo"):
        raise ValueError("Unknown data source")
    model = OUT / "demo.json" if source == "demo" else None
    return model, hashlib.sha256(model.read_bytes() if model else b"teacher").hexdigest()


def record(source, jobs):
    model, fingerprint = source_model(source)
    (OUT / source).mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    rows = []
    with ProcessPoolExecutor(jobs) as pool:
        futures = [pool.submit(collect, seed, source, model, fingerprint) for seed in TRAIN]
        for f in as_completed(futures):
            rows.append(f.result())
            if len(rows) % 16 == 0:
                print(source, len(rows), "scans", sum(r["scans"] for r in rows),
                      Counter(r["status"] for r in rows), round(time.monotonic()-start, 1), flush=True)
    rows.sort(key=lambda r: r["seed"])
    (OUT / f"{source}-runs.json").write_text(json.dumps(rows, indent=2)+"\n")


def balanced_indices(lengths, count, rng):
    """Sample every scan before reuse within a course, equal exposure across courses."""
    import numpy as np
    if not lengths or min(lengths) < 1 or max(lengths) > count:
        raise ValueError("Missing course or insufficient samples per course")
    order = []
    offset = 0
    for length in lengths:
        order.append(offset + np.resize(rng.permutation(length), count))
        offset += length
    return np.stack(order, axis=1)


def load_samples(source):
    """Fail on missing, stale or interchanged trajectories before gradient updates."""
    import numpy as np
    _, fingerprint = source_model(source)
    for course_id in TRAIN:
        path = OUT/source/f"{course_id}.npz"
        with np.load(path, allow_pickle=False) as data:
            report = json.loads(str(data["report"]))
            samples = data["samples"]
            if (str(data["fingerprint"]) != fingerprint or report["seed"] != course_id
                    or samples.shape != (report["scans"], 73) or not np.isfinite(samples).all()):
                raise ValueError(f"Invalid training data: {path}")
            yield samples


def fit(task):
    import numpy as np
    import torch
    name, seed = task
    rng = np.random.default_rng(20261218)
    sources = ["teacher", "demo"] if name == "mixed" else ["teacher"]
    per_epoch = 32 // len(sources)
    datasets = []
    for source in sources:
        parts = list(load_samples(source))
        order = balanced_indices(list(map(len, parts)), per_epoch*rec.EPOCHS, rng)
        index = torch.from_numpy(order.reshape(rec.EPOCHS, -1))
        datasets.append((torch.from_numpy(np.concatenate(parts)), iter(index)))
        del parts

    def draw(_gen):
        return torch.cat([data[next(indices)] for data, indices in datasets])
    rec.fit_network(name, seed, OUT, draw)


def evaluate(phase, courses, models, jobs):
    """Run the same courses on all candidates. No traces from these runs are saved."""
    paths = {s: course(c) for s, c in courses.items()}
    (OUT/f"{phase}-conditions.json").write_text(json.dumps(list(courses.values()), indent=2)+"\n")
    rows = []
    tracks = {}
    with ThreadPoolExecutor(jobs) as pool:
        tasks = {pool.submit(rollout, s, path, model, False): (s, name)
                 for s, path in paths.items() for name, model in models.items()}
        for task in as_completed(tasks):
            seed, name = tasks[task]
            stats, _ = task.result()
            if seed in TEST:
                tracks.setdefault(seed, {})[name] = dict(dt=stats.pop("frame_dt"),
                                                        frames=stats.pop("track_frame_mm_mrad"))
            rows.append(dict(seed=seed, model=name, **stats))
            if len(rows) % 16 == 0:
                print(phase, len(rows), "/", len(tasks), flush=True)
    rows.sort(key=lambda r: (r["seed"], r["model"]))
    if tracks:
        (OUT/f"{phase}-tracks.json").write_text(json.dumps(tracks, sort_keys=True, separators=(",", ":"))+"\n")
    (OUT/f"{phase}-scores.json").write_text(json.dumps(rows, indent=2)+"\n")
    groups = {m: [r for r in rows if r["model"] == m] for m in models}
    for model, results in groups.items():
        print(phase, model, Counter(r["status"] for r in results), flush=True)
    return groups


def train(name, jobs):
    with ProcessPoolExecutor(min(len(rec.mem.STARTS), jobs)) as pool:
        list(pool.map(fit, [(name, s) for s in rec.mem.STARTS]))
    candidates = {f"{name}-{s}": OUT / f"{name}-{s}.json" for s in rec.mem.STARTS}
    groups = evaluate("choose-"+name, VALID, candidates, jobs)
    ranks = {m: rec.rank(rows, VALID) for m, rows in groups.items()}
    winner = min(ranks, key=ranks.get)
    print("selected", winner, ranks, flush=True)
    (OUT/f"{name}.json").write_bytes(candidates[winner].read_bytes())
    (OUT/f"{name}-choice.json").write_text(json.dumps(dict(selected=winner, ranks=ranks), indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser()
    stages = ("teacher", "train-demo", "demo", "train-mixed", "test", "grid")
    parser.add_argument("stage", choices=(*stages, "all"))
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    os.environ.update(KE_PHYSICS_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    OUT.mkdir(parents=True, exist_ok=True)
    for stage in stages if args.stage == "all" else [args.stage]:
        if stage == "test":
            evaluate(stage, TEST, {"previous": rec.FOLDER/"mixed.json", "demo": OUT/"demo.json",
                                   "mixed": OUT/"mixed.json", "scene": rec.FOLDER/"network.json"}, args.jobs)
        elif stage == "grid":
            evaluate(stage, TEST, {"grid": "grid"}, min(4, args.jobs))
        elif stage.startswith("train-"):
            train(stage[6:], args.jobs)
        else:
            record(stage, args.jobs)


if __name__ == "__main__":
    main()
