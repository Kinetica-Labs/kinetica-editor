"""Distill a local MPPI controller and relabel independent student rollouts in Box3D."""

import argparse
import csv
import json
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor
from math import atan2, cos, remainder, sin, tau
from pathlib import Path
from random import Random

import torch
from eval_route import ROOT, reference
from torch import nn
from train_route import rollout
from tunnel_course import Course
from tunnel_mppi import CRUISE, tunnel_command

# Training only. Keep the five benchmark courses out of all supervised samples.
TRAINING = (
    (Course(1.31, 6.1, 1.00, -0.39, -1), 0.13, -9.0, 3287, 0),
    (Course(1.55, 6.3, 1.15, 0.59), -0.12, 11.0, 3419, 20),
    (Course(1.21, 5.7, 0.96, -0.47), 0.10, 7.0, 6041, 30),
    (Course(1.72, 7.0, 1.18, 0.68, -1), -0.11, -6.0, 9203, 12),
)


def synthetic(n, seed):
    rng = Random(seed)
    samples = []
    for _ in range(n):
        scale = rng.choice((0.2, 0.35, 1.0))
        d, a = scale * rng.uniform(-0.24, 0.24), scale * rng.uniform(-0.4, 0.4)
        k = rng.uniform(-1.0, 1.0) if rng.random() < 0.8 else 0.0
        v = rng.uniform(-0.18, 1.25) if scale == 1.0 else rng.uniform(0.55, 1.12)
        w = v * k + rng.uniform(-1.5, 1.5) * scale
        x = [d, sin(a), cos(a), k, k, v / CRUISE, w / (2 * CRUISE / 0.55)]
        samples.append((x, tunnel_command(d, a, k, v, w)))
    return samples


def relabel(run, course):
    """Only labels see the true signed error and mean curvature over the next 30 cm."""
    points, index, _ = reference(course.sample)
    samples = []
    for row, features in run["observations"]:
        _, x, z, yaw, *_ = run["track"][row]
        i = int(index.query([x, z])[1])
        px, pz, ux, uz = points[i]
        d = (z - pz) * ux - (x - px) * uz
        a = remainder(yaw - atan2(uz, ux), tau)
        phase = tau * i / len(points)
        k = sum(course.sample(phase + tau * ds / course.period)[4] for ds in (0.0, 0.10, 0.20, 0.30)) / 4
        v, w = features[5] * CRUISE, features[6] * (2 * CRUISE / 0.55)
        samples.append((features, tunnel_command(d, a, k, v, w)))
    return samples


def check_actions(run, net):
    """Reject missing, stale or wrong-checkpoint telemetry before labeling."""
    if not run.get("observations") or run.get("controller") != "mlp":
        raise ValueError("Expected student observations")
    indices, x = zip(*run["observations"])
    recorded = torch.tensor([run["track"][i][4:6] for i in indices])
    with torch.no_grad():
        predicted = net(torch.tensor(x))
    if not torch.allclose(predicted, recorded, rtol=0.0, atol=2e-6):
        raise ValueError("Student observations and commands disagree")


def collect(args, case, net):
    course, offset, angle, seed, loss = case
    path = args.out / f"train-{seed}.kscene"
    path.write_text(course.scene(offset, angle).replace('"../models/', f'"{ROOT}/examples/models/'))
    env = dict(
        os.environ,
        KE_ROUTE_MODEL=str((args.out / "imitation.json").resolve()),
        KE_ROUTE_SCAN_FAULT=json.dumps({"seed": seed, "loss": loss / 100}),
    )
    cmd = [args.binary, "--tunnel", "--samples", str(seed), path, "34", "trained", "0"]
    run = json.loads(subprocess.check_output(cmd, env=env))
    check_actions(run, net)
    if run["scan_fault"]["loss"] != loss / 100:
        raise ValueError("Missing lidar mask")
    path.with_suffix(".json").write_text(json.dumps(run))
    print("student", seed, len(run["observations"]), "samples, contact", run["collision"], flush=True)
    return relabel(run, course)


def tensors(rows):
    x, y = zip(*rows)
    return torch.tensor(x), torch.tensor(y)


def network():
    return nn.Sequential(
        nn.Linear(7, 24), nn.Tanh(), nn.Linear(24, 16), nn.Tanh(), nn.Linear(16, 2), nn.Tanh()
    )


def export(net, path, **metadata):
    layers = [[m.weight.tolist(), m.bias.tolist()] for m in net[::2]]
    path.write_text(
        json.dumps(dict(layers=layers, **metadata), allow_nan=False, separators=(",", ":")) + "\n"
    )


def train(args):
    torch.manual_seed(args.seed)
    net = network()
    x, y = tensors(synthetic(8192, args.seed))
    test, target = tensors(synthetic(1024, args.seed + 1))

    def fit(stage, steps, lr, actual=None):
        optimizer = torch.optim.AdamW(net.parameters(), lr=lr)
        schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, steps, eta_min=lr / 40)
        for step in range(steps + 1):
            if step % 50 == 0 or step == steps:
                with torch.no_grad():
                    mae = (net(test) - target).abs().mean(0).tolist()
                writer.writerow((stage, step, *mae))
                log.flush()
            if step == steps:
                break
            idx = torch.randint(len(x), (192,))
            loss = (net(x[idx]) - y[idx]).square().mean()
            if actual is not None:
                inputs, labels = actual
                idx = torch.randint(len(inputs), (96,))
                loss = loss + 0.5 * (net(inputs[idx]) - labels[idx]).square().mean()
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            schedule.step()
        print(stage, "holdout MAE", mae, flush=True)
        export(
            net,
            args.out / (stage + ".json"),
            training="tunnel-mppi-" + stage,
            seed=args.seed,
            steps=steps,
            synthetic=len(x),
            student_samples=len(actual[0]) if actual is not None else 0,
            holdout_mae=mae,
        )

    with (args.out / "training.csv").open("w") as log:
        writer = csv.writer(log)
        writer.writerow(("stage", "step", "holdout_throttle_mae", "holdout_turn_mae"))
        fit("imitation", 1600, 0.006)
        with ThreadPoolExecutor(args.jobs) as pool:
            samples = pool.map(lambda case: collect(args, case, net), TRAINING)
            actual = tensors([row for run in samples for row in run])
        fit("dagger", 650, 0.0015, actual)


def refine(out):
    """Trade imitation against the consequences of driving in a differentiable axle model."""
    checkpoint = json.loads((out / "dagger.json").read_text())
    seed = checkpoint["seed"] + 2
    torch.manual_seed(seed)
    net = network()
    with torch.no_grad():
        for layer, (weight, bias) in zip(net[::2], checkpoint["layers"], strict=True):
            layer.weight.copy_(torch.tensor(weight))
            layer.bias.copy_(torch.tensor(bias))
    x, y = tensors(synthetic(1024, seed))
    steps = 300
    optimizer = torch.optim.Adam(net.parameters(), lr=0.0014)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, steps, eta_min=0.00003)
    with (out / "rollout.csv").open("w") as log:
        writer = csv.writer(log)
        writer.writerow(("step", "validation_cost", "teacher_mse"))
        for step in range(steps + 1):
            if step % 25 == 0:
                with torch.no_grad(), torch.random.fork_rng(devices=[]):
                    torch.manual_seed(seed + 1)
                    val = float(rollout(net, 512, 32, 1.0, True, 2.0, tunnel=True))
                    anchor = float((net(x) - y).square().mean())
                writer.writerow((step, val, anchor))
                log.flush()
            if step == steps:
                break
            idx = torch.randint(len(x), (128,))
            loss = (
                rollout(net, 96, 32, 1.0, True, 2.0, tunnel=True)
                + 0.55 * (net(x[idx]) - y[idx]).square().mean()
            )
            optimizer.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 2.0)
            optimizer.step()
            schedule.step()
    export(
        net,
        out / "combined.json",
        training="tunnel-mppi-combined",
        parent="dagger.json",
        seed=seed,
        steps=steps,
        validation_cost=val,
        anchor_mse=anchor,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/slalom-release/ke_slalom_eval")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=3919)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument(
        "--refine", action="store_true", help="Continue from dagger.json with a rollout objective"
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if any(name in os.environ for name in ("KE_ROUTE_LINEAR", "KE_ROUTE_ANGULAR", "KE_ROUTE_YAW")):
        parser.error("Use the default steering calibration for distillation")
    torch.set_num_threads(1)
    if args.refine:
        refine(args.out)
    else:
        train(args)
