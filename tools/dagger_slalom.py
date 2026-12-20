"""Train and compare a fixed-width slalom policy on disjoint procedural courses."""
from concurrent.futures import ThreadPoolExecutor
from math import atan2, cos, hypot, pi, sin
import argparse
import json
import random
import re
import runpy

import distill_slalom as ds

BASE = ds.STUDENT.parent.with_suffix("")
TEACHER = BASE.with_name("two_wheels_evolution.kscene.graph") / "navigate.py"
OUT = ds.WORK / "dagger"
# Signs indicate the OPEN side. Course seeds also identify independent sensor noise.
TRAIN = dict(enumerate(("+++", "---", "+-+", "-+-", "++-", "--+", "-++", "+--", "+++", "+-+"), 100))
VAL = {200: "---", 201: "-+-", 202: "++-"}
TEST = {300: "+++", 301: "---", 302: "+-+", 303: "-+-", 304: "--+", 305: "+--"}


def geometry(seed, pattern):
    rng = random.Random(seed)
    centers = [x + rng.uniform(-.32, .32) for x in (1.4, 4.4, 7.4)]
    gx, gz = 8.6 + rng.uniform(-.23, .30), rng.uniform(-.8, .8)
    objects = {}
    current = None
    out = []
    for line in BASE.read_text(encoding="utf-8").splitlines(keepends=True):
        obj = re.match(r"  object id (\d+)\b", line)
        if obj:
            current = int(obj[1])
        if line.startswith("  shape ") and (current == 16 or current in range(63, 72)):
            prefix, pose = line.split(" position ")
            x, y, z, tail = pose.split(" ", 3)
            if current == 16:
                x, z = gx, gz
            else:
                gate = (current-63)//3
                sign = 1 if pattern[gate] == "+" else -1
                x = centers[gate]
                z = abs(float(z)) * sign * (1 if (current-63)%3 == 2 else -1)
            objects[current] = (x, z)
            line = f"{prefix} position {x:.4f} {y} {z:.4f} {tail}"
        out.append(line)
    if len(objects) != 10:
        raise ValueError("Missing slalom geometry")
    return "".join(out)


def record(task):
    seed, pattern, model = task
    layout = OUT / f"{seed}.kscene"
    if not layout.exists() or layout.read_text(encoding="utf-8") != geometry(seed, pattern):
        raise RuntimeError("Prepare the matching course before evaluation")
    args = ["--course", layout, "--trace"]
    if model != "teacher":
        args.append("--student")
        if model != "baseline":
            args.append(OUT / f"{model}.json")
    result = ds.rollout(seed, *args)
    (OUT / f"{model}-{seed}.jsonl").write_text(result, encoding="utf-8")
    row = json.loads(result.splitlines()[-1])
    print(seed, pattern, model, row["status"], row["gates"], round(row["time_s"], 2), flush=True)
    return row


def collect(courses, models, jobs=3):
    OUT.mkdir(exist_ok=True, parents=True)
    for seed, pattern in courses.items():
        (OUT / f"{seed}.kscene").write_text(geometry(seed, pattern), encoding="utf-8")
    tasks = [(s, pattern, model) for model in models for s, pattern in courses.items()]
    with ThreadPoolExecutor(jobs) as pool:
        return list(pool.map(record, tasks))


def read_run(name, seed):
    source = OUT / f"{name}-{seed}.jsonl"
    rows = [json.loads(line) for line in source.read_text(encoding="utf-8").splitlines()]
    return rows[:-1], rows[-1]


def demonstrations(courses, augment):
    data, used = [], []
    for seed in courses:
        _, report = read_run("teacher", seed)
        if report["status"] == "finish":
            data.extend(ds.examples(seed, augment, OUT))
            used.append(seed)
    if not data:
        raise ValueError("No successful teacher trajectories")
    return data, used


def mirrored(example):
    # Reflection about X maps azimuth i to (-i) modulo the number of sectors.
    features, direction = example
    dx, dz, *ring = features
    return [dx, -dz, ring[0], *ring[:0:-1]], -direction


def noisy_inputs(inputs):
    # One in four clean. GNSS uncertainty changes the apparent goal, not the
    # relative lidar geometry or the teacher's course. Sector ranges are in 3 m units.
    import torch
    cep = inputs.new_tensor([0., .02, .10, .25])[torch.randint(4, (len(inputs), 1))]
    result = inputs.clone()
    result[:, :2] += torch.randn_like(inputs[:, :2]) * cep / (1.1774 * inputs.new_tensor([4., 1.5]))
    ring = inputs[:, 2:]
    jitter = .01 * torch.randn_like(ring) * (1. - ring)
    result[:, 2:] = torch.where((cep > 0) & (ring > 0), (ring + jitter).clamp(0, 1), ring)
    return result


def fit(name, corrections=()):
    train, used = demonstrations(TRAIN, True)
    validation, held = demonstrations(VAL, False)
    train.extend(corrections)
    pairs = [item for sample in train for item in (sample, mirrored(sample))]
    augment = noisy_inputs if name == "robust" else None
    stats = ds.fit(pairs, validation, {name: (16,)}, OUT, epochs=100, augment_batch=augment)[name]
    stats.update(train_courses=used, validation_courses=held, corrections=len(corrections))
    (OUT / f"{name}-training.json").write_text(json.dumps(stats, indent=2)+"\n")


def baseline_stage(jobs):
    fit("varied")
    collect(TRAIN, ["varied"], jobs)


def expert_label(expert, nav, row):
    """Course to the teacher's visible look-ahead, before steering saturation."""
    x, _, z = row["fix"]
    gx, _, gz = row["goal"]
    if not nav.path or hypot(gx-x, gz-z) < .65 or nav.age > .55:
        return None
    here = expert["cell"](x, z)
    if here in nav.blocked:
        return None
    end = nav.path[-1]
    for p in [end, *reversed(nav.path[:120])]:
        if expert["clear"](here, p, nav.blocked):
            if p == expert["cell"](gx, gz):
                tx, tz = gx, gz
            else:
                tx, tz = (v * expert["CELL"] for v in p)
            if hypot(tx-x, tz-z) >= .15:
                return atan2(tz-z, tx-x)
            break
    return None


def label(seed):
    """Replay observations from the student in order, without showing the expert future fixes."""
    if seed not in TRAIN:
        raise ValueError("Teacher corrections are restricted to training courses")
    student = runpy.run_path(str(ds.STUDENT))
    expert = runpy.run_path(str(TEACHER))
    nav = expert["Navigator"]()
    rows, _ = read_run("varied", seed)
    corrections = []
    scan, last = None, None
    for i, row in enumerate(rows):
        if "scan" in row:
            scan = row["scan"]
            hits = student["points"](scan["ranges"], row["attitude"])
        dt = (row["frame"] - last)/60 if last else 0.
        last = row["frame"]
        if scan is None or dt <= 0.:
            continue
        command = nav.step(row["fix"], row["goal"], scan, row["attitude"], dt)
        if i % 2 or command == (0., 0.):
            continue
        course = expert_label(expert, nav, row)
        if course is None:
            continue
        dx = row["goal"][0]-row["fix"][0]
        dz = row["goal"][2]-row["fix"][2]
        corrections.append((student["features"](dx, dz, hits), course))
    print(seed, "expert labels", len(corrections), flush=True)
    return corrections


def aggregate(jobs, name="dagger"):
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        data = [item for batch in pool.map(label, TRAIN) for item in batch]
    if not data:
        raise ValueError("Missing teacher labels")
    fit(name, data)


def noisy_scene(scene, cm):
    # Only the horizontal GNSS accuracy changes. IMU and lidar keep their original settings.
    spec = "h_acc_m 0 v_acc_m 0 vel_acc_m_s 0 corr_s 0"
    if scene.count(spec) != 1 or scene.count("gnss noise 0 seed 0") != 1:
        raise ValueError("Expected one ideal GNSS receiver")
    if cm == 0:
        return scene
    return scene.replace("gnss noise 0 seed 0", "gnss noise 1 seed 0").replace(
        spec, f"h_acc_m {cm/100:g} v_acc_m 0 vel_acc_m_s 0 corr_s 1")


def noise_trial(task):
    seed, cm, name = task
    layout = OUT / f"{seed}-cep{cm}.kscene"
    model = OUT / f"{name}.json"
    result = ds.rollout(seed, "--student", model, "--metrics", "--course", layout)
    row = dict(seed=seed, cep_cm=cm, model=name, **json.loads(result))
    print(seed, cm, row["status"], row["gates"], round(row["error_m"], 3), flush=True)
    return row


def noise_test(name, jobs, levels=(2, 10, 25)):
    tasks = []
    for cm in levels:
        for seed, pattern in TEST.items():
            scene = noisy_scene(geometry(seed, pattern), cm)
            (OUT / f"{seed}-cep{cm}.kscene").write_text(scene, encoding="utf-8")
            tasks.append((seed, cm, name))
    with ThreadPoolExecutor(jobs) as pool:
        results = list(pool.map(noise_trial, tasks))
    (OUT / f"{name}-noise.json").write_text(json.dumps(results, indent=2)+"\n")


def summarize():
    # Only the runs with ideal GNSS are used to measure path length. Sample yaw at 5 Hz.
    yaw = runpy.run_path(str(ds.STUDENT))["yaw_of"]
    data = []
    for name in ("baseline", "varied", "dagger"):
        for seed, pattern in TEST.items():
            rows, score = read_run(name, seed)
            fixes = [(row["fix"][0], row["fix"][2]) for row in rows]
            length = sum(hypot(x-a, z-b) for (x,z), (a,b) in zip(fixes, fixes[1:]))
            angles = [yaw(row["attitude"]) for row in rows[::12]]
            turn = sum(abs(atan2(sin(b-a), cos(b-a))) for a, b in zip(angles, angles[1:]))
            data.append(dict(model=name, seed=seed, openings=pattern, length_m=length,
                             yaw_travel_deg=turn*180/pi, **score))
    (OUT / "comparison.json").write_text(json.dumps(data, indent=2)+"\n")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("collect", "imitate", "aggregate", "robust", "test", "noise", "all"))
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    if args.stage in ("collect", "all"):
        collect({**TRAIN, **VAL}, ["teacher"], args.jobs)
    if args.stage in ("imitate", "all"):
        baseline_stage(args.jobs)
    if args.stage in ("aggregate", "all"):
        aggregate(args.jobs)
    if args.stage == "robust":
        aggregate(args.jobs, "robust")
    if args.stage in ("test", "all"):
        collect(TEST, ["baseline", "varied", "dagger"], args.jobs)
        summarize()
    if args.stage in ("noise", "all"):
        noise_test("dagger", args.jobs)


if __name__ == "__main__":
    main()
