"""Distil continuous robot-frame commands from the deployed sensor-fusion graph."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from math import atan2, cos, hypot, pi, sin
import runpy

import dagger_slalom as d
import eval_slalom_fusion as ev

OUT = d.ds.WORK / "local"
SCENE = d.BASE.with_name("two_wheels_local.kscene")
STUDENT = SCENE.with_suffix(".kscene.graph") / "student.py"
TEACHER = ev.ROBUST.with_name("student.py")


def simulate(task):
    seed, cm, variant = task
    # Second sensor realization uses the same geometry with a seed offset of 1000.
    layout_seed = seed % 1000
    courses = {**d.TRAIN, **d.VAL, **d.TEST, **ev.SPLITS["fresh"]}
    course = OUT / f"{seed}-cep{cm}.kscene"
    layout = d.noisy_scene(d.geometry(layout_seed, courses[layout_seed]), cm)
    if not course.exists() or course.read_text(encoding="utf-8") != layout:
        course.write_text(layout, encoding="utf-8")
    args = ["--metrics", "--course", course]
    if variant == "teacher":
        args += ["--fused"]
    elif variant == "saved":
        args += ["--local"]
    else:
        args += ["--local", OUT / f"{variant}.json"]
    if seed in d.TRAIN or seed in d.VAL:
        args += ["--trace"]
    result = d.ds.rollout(seed, *args)
    if "--trace" in args:
        (OUT / f"{variant}-{seed}-{cm}.jsonl").write_text(result, encoding="utf-8")
    stats = json.loads(result.splitlines()[-1])
    print(variant, seed, cm, stats["status"], stats["gates"], round(stats["time_s"], 1),
          round(stats["error_m"], 3), flush=True)
    return dict(seed=seed, cm=cm, variant=variant, **stats)


def collect(tasks, jobs, name):
    OUT.mkdir(exist_ok=True, parents=True)
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        rows = list(pool.map(simulate, tasks))
    (OUT / f"{name}-scores.json").write_text(json.dumps(rows, indent=2)+"\n")


def teacher(jobs):
    collect([(seed, cm, "teacher") for cm in (2, 25) for seed in (*d.TRAIN, *d.VAL)], jobs, "teacher")


def mirror(x, y):
    return [x[0], -x[1], x[2], *x[13:2:-1], x[14], -x[15]], [y[0], -y[1]]


def observations(task):
    # Supervise from the original controller, including states reached by the student.
    import random
    seed, cm, variant = task
    if seed not in d.TRAIN and not (seed in d.VAL and variant == "teacher"):
        raise ValueError("Reserved course")
    local = runpy.run_path(str(STUDENT))
    expert = runpy.run_path(str(TEACHER))
    net = json.loads(ev.ROBUST.read_bytes())
    rng = random.Random(seed*100 + cm)
    obs = local["Observer"]()
    data = []
    scan = None
    last = None
    with (OUT / f"{variant}-{seed}-{cm}.jsonl").open() as file:
        for i, line in enumerate(file):
            row = json.loads(line)
            if "frame" not in row:
                break
            q = row["attitude"]
            if "scan" in row:
                scan = row["scan"]
                hits = expert["points"](scan["ranges"], q)
            if not scan:
                continue
            dt = (row["frame"] - last)/60 if last is not None else 0.
            last = row["frame"]
            obs.step(scan, q, dt)
            dx = row["goal"][0]-row["pos_x"]
            dz = row["goal"][2]-row["pos_z"]
            if not dt or obs.age > .55 or hypot(dx, dz) < .65 or i % 4:
                continue
            course = expert["infer"](expert["features"](dx, dz, hits), net)
            offsets = [0.]
            if seed in d.TRAIN:
                offsets.append(rng.uniform(-.55, .55))
            for offset in offsets:
                yaw = obs.yaw + offset
                x = local["features"](dx, dz, obs.hits, yaw, row["speed_mps"], obs.rate)
                error = local["wrap"](course-yaw)
                turn = max(-.85, min(.85, 2.8*error))
                y = [max(0., cos(error))**6*(1-.82*abs(turn)), turn/.85]
                data.append((x, y))
                if seed in d.TRAIN:
                    data.append(mirror(x, y))
    return data


def fit(names, jobs, corrections=()):
    from concurrent.futures import ProcessPoolExecutor
    train = [(s, cm, "teacher") for s in d.TRAIN for cm in (2, 25)]
    for correction in corrections:
        train.extend((s, 10, correction) for s in d.TRAIN)
    valid = [(s, cm, "teacher") for s in d.VAL for cm in (2, 25)]
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        data = [pair for rows in pool.map(observations, train) for pair in rows]
        held = [pair for rows in pool.map(observations, valid) for pair in rows]
    import torch
    from torch import nn
    torch.set_num_threads(1)
    x, y = map(torch.tensor, zip(*data))
    vx, vy = map(torch.tensor, zip(*held))
    for name, widths in names.items():
        torch.manual_seed(42)
        layers = []
        size = 16
        for width in widths:
            layers.extend((nn.Linear(size, width), nn.Tanh()))
            size = width
        net = nn.Sequential(*layers, nn.Linear(size, 2))
        optimizer = torch.optim.AdamW(net.parameters(), lr=.007)
        best = float("inf")
        for epoch in range(1, 81):
            for batch in torch.randperm(len(x)).split(512):
                inputs = x[batch]
                # Discourage copying the last motion rather than reacting to obstacles.
                inputs[:, 14:] += .10*torch.randn_like(inputs[:, 14:])
                optimizer.zero_grad()
                loss = nn.functional.smooth_l1_loss(net(inputs), y[batch], beta=.18)
                loss.backward()
                optimizer.step()
            with torch.no_grad():
                errors = (net(vx)-vy).abs().mean(0)
                score = float(errors.sum())
                if score < best:
                    best = score
                    weights = [[layer.weight.tolist(), layer.bias.tolist()] for layer in net
                               if isinstance(layer, nn.Linear)]
                    stats = dict(epoch=epoch, parameters=sum(t.numel() for t in net.parameters()),
                                 samples=len(x), validation=len(vx), widths=widths,
                                 mae_mps=float(errors[0])*.4416, mae_rad_s=float(errors[1])*1.887)
        (OUT / f"{name}.json").write_text(json.dumps(weights, separators=(",", ":"))+"\n")
        (OUT / f"{name}-training.json").write_text(json.dumps(stats, indent=2)+"\n")
        print(name, stats, flush=True)


ARCHS = {"small": (24,), "wide": (48, 24)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("teacher", "fit", "validate", "aggregate", "test", "install", "benchmark"))
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--model", choices=(*ARCHS, "corrected", "round2"), default="small")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    if args.stage == "teacher":
        teacher(args.jobs)
    elif args.stage == "fit":
        fit(ARCHS, args.jobs)
    elif args.stage == "aggregate":
        if args.model not in ("small", "corrected"):
            parser.error("select small for round one or corrected for round two")
        collect([(s, 10, args.model) for s in d.TRAIN], args.jobs, args.model)
        if args.model == "small":
            fit({"corrected": ARCHS["small"]}, args.jobs, ("small",))
        else:
            fit({"round2": ARCHS["small"]}, args.jobs, ("small", "corrected"))
    elif args.stage == "install":
        weights = (OUT / f"{args.model}.json").read_bytes()
        runpy.run_path(str(STUDENT))["check_network"](json.loads(weights))
        STUDENT.with_name("network.json").write_bytes(weights)
    elif args.stage == "benchmark":
        collect([(s+offset, cm, "saved") for cm in (25, 10)
                 for offset in (0, 1000) for s in ev.SPLITS["fresh"]], args.jobs, "saved")
    else:
        courses = d.VAL if args.stage == "validate" else d.TEST
        collect([(s, cm, args.model) for cm in (2, 25) for s in courses], args.jobs,
                f"{args.model}-{args.stage}")


if __name__ == "__main__":
    main()
