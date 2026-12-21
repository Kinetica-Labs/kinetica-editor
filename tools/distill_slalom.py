"""Distil successful Kinetica teacher rollouts into a small lidar steering policy."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from math import atan2, hypot, pi
from pathlib import Path
import random
import runpy
import subprocess

from evolve_slalom import ROOT, RUNNER

STUDENT = ROOT / "examples/scenes/two_wheels_distilled.kscene.graph/student.py"
WORK = ROOT / "build/distill"
ARCHS = {"small": (16,), "medium": (32, 16), "large": (64, 32)}
TRAIN = (0, 4, 5, 6)
VALIDATION = (8,)
SELECTION = (9, 10, 11)
TEST = (12, 13, 14, 15, 16)


def rollout(seed, *options):
    cmd = [str(RUNNER), str(seed), *map(str, options)]
    return subprocess.check_output(cmd, text=True, timeout=240)


def collect(seed):
    text = rollout(seed, "--trace")
    report = json.loads(text.splitlines()[-1])
    (WORK / f"teacher-{seed}.jsonl").write_text(text, encoding="utf-8")
    return report


def examples(seed, augment, folder=WORK):
    # A look-ahead on the teacher's measured GNSS path provides continuous course
    # targets, even when the actual steering action was clipped by the controller.
    module = runpy.run_path(str(STUDENT))
    rows = [json.loads(line) for line in (folder / f"teacher-{seed}.jsonl").read_text().splitlines()]
    if rows.pop()["status"] != "finish":
        raise ValueError(f"Unsuccessful teacher {seed}")
    rng = random.Random(seed)
    hits = None
    for i, row in enumerate(rows):
        if "scan" in row:
            hits = module["points"](row["scan"]["ranges"], row["attitude"])
        if hits is None or i % 4:
            continue
        x, _, z = row["fix"]
        dx, dz = row["goal"][0]-x, row["goal"][2]-z
        if hypot(dx, dz) < .55:
            continue
        for j in range(i+1, len(rows)):
            tx, _, tz = rows[j]["fix"]
            if hypot(tx-x, tz-z) >= .38:
                break
        else:
            continue
        offsets = [(0., 0.)]
        if augment:
            offsets.extend((rng.uniform(-.10, .10), rng.uniform(-.20, .20)) for _ in range(3))
        for ox, oz in offsets:
            direction = atan2(tz-z-oz, tx-x-ox)
            yield module["features"](dx, dz, hits, ox, oz), direction


def train():
    train_data = (item for s in TRAIN for item in examples(s, True))
    valid_data = (item for s in VALIDATION for item in examples(s, False))
    results = fit(train_data, valid_data, ARCHS, WORK)
    (WORK / "training.json").write_text(json.dumps(results, indent=2)+"\n")


def fit(train_data, valid_data, architectures, destination, epochs=160, augment_batch=None):
    import torch
    from torch import nn

    torch.set_num_threads(1)
    bins = torch.arange(16) * (pi/8)

    def data(samples):
        x, angles = zip(*samples)
        a = torch.tensor(angles)
        soft = torch.softmax(9 * torch.cos(a[:, None] - bins), dim=1)
        return torch.tensor(x), soft, a

    x, target, _ = data(train_data)
    vx, vt, va = data(valid_data)
    results = {}
    for name, widths in architectures.items():
        torch.manual_seed(42)
        layers = []
        inputs = 14
        for hidden in widths:
            layers.extend([nn.Linear(inputs, hidden), nn.Tanh()])
            inputs = hidden
        net = nn.Sequential(*layers, nn.Linear(inputs, 16))
        opt = torch.optim.AdamW(net.parameters(), lr=.008, weight_decay=.0001)
        best = float("inf")

        def loss(logits, y):
            return nn.functional.kl_div(logits.log_softmax(1), y, reduction="batchmean")

        for epoch in range(1, epochs+1):
            for batch in torch.randperm(len(x)).split(256):
                opt.zero_grad()
                inputs = x[batch]
                if augment_batch is not None:
                    inputs = augment_batch(inputs)
                loss(net(inputs), target[batch]).backward()
                opt.step()
            with torch.no_grad():
                logits = net(vx)
                val = float(loss(logits, vt))
                if val < best:
                    best = val
                    prob = logits.softmax(1)
                    delta = torch.atan2(prob @ bins.sin(), prob @ bins.cos()) - va
                    mae = float(torch.atan2(delta.sin(), delta.cos()).abs().mean())*180/pi
                    params = [[layer.weight.tolist(), layer.bias.tolist()] for layer in net
                              if isinstance(layer, nn.Linear)]
                    results[name] = dict(widths=widths, parameters=sum(p.numel() for p in net.parameters()),
                                         samples=len(x), validation=len(vx), epoch=epoch, kl=best, mae_deg=mae)
        def compact(item):
            return [compact(x) for x in item] if isinstance(item, list) else round(item, 6)
        (destination / f"{name}.json").write_text(json.dumps(compact(params), separators=(",", ":"))+"\n")
        print(name, results[name], flush=True)
    return results


def compare(pool, names, seeds, output):
    def run(task):
        name, seed = task
        options = [] if name == "teacher" else ["--student"]
        if name in ARCHS or name == "zero-lidar":
            options.append(WORK / f"{name}.json")
        return dict(model=name, seed=seed, **json.loads(rollout(seed, *options)))

    rows = []
    for row in pool.map(run, [(name, seed) for name in names for seed in seeds]):
        rows.append(row)
        print(row, flush=True)
    (WORK / output).write_text(json.dumps(rows, indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["collect", "train", "compare", "install", "test", "ablate"])
    parser.add_argument("--model", choices=list(ARCHS))
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    WORK.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        if args.stage == "collect":
            for status in pool.map(collect, (*TRAIN, *VALIDATION)):
                print(status, flush=True)
        elif args.stage == "train":
            train()
        elif args.stage == "compare":
            compare(pool, ARCHS, SELECTION, "comparison.json")
        elif args.stage == "install":
            if not args.model:
                parser.error("specify --model for installation")
            data = (WORK / f"{args.model}.json").read_bytes()
            runpy.run_path(str(STUDENT))["check_network"](json.loads(data))
            STUDENT.with_name("network.json").write_bytes(data)
        elif args.stage == "ablate":
            model = json.loads(STUDENT.with_name("network.json").read_bytes())
            for row in model[0][0]:
                row[2:] = [0.] * 12
            (WORK / "zero-lidar.json").write_text(json.dumps(model))
            compare(pool, ["zero-lidar"], TEST, "zero-lidar-scores.json")
        else:
            compare(pool, ["student", "teacher"], TEST, "test.json")


if __name__ == "__main__":
    main()
