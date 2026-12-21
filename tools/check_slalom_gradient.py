"""Audit the frozen steering weights on the full, course-balanced, mirror-averaged training loss."""
import argparse
import hashlib
import json
import math
import os

import train_slalom_coverage as bench


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--validate", action="store_true",
                        help="Also drive the fixed -0.01 percent probe on the 16 validation courses")
    args = parser.parse_args()
    import numpy as np
    import torch
    import torch.nn.functional as fun

    torch.set_num_threads(1)
    torch.set_default_dtype(torch.float64)
    checkpoint = bench.OUT/"mixed.json"
    original = checkpoint.read_bytes()
    layers = json.loads(original)[1]
    shapes = [np.shape(v) for layer in layers for v in layer]
    theta = torch.tensor(np.concatenate([np.ravel(v) for layer in layers for v in layer]))
    parts = [part for source in ("teacher", "demo") for part in bench.load_samples(source)]
    rows = torch.from_numpy(np.concatenate(parts)).double()
    weights = torch.cat([torch.full((len(part),), 1./(2*len(parts)*len(part))) for part in parts])
    del parts
    assert abs(2*weights.sum().item()-1) < 1e-12
    # Each scan and its reflection have the same probability within a course.
    ids = [0, *range(35, 0, -1), 36, 37, *range(72, 37, -1)]

    def evaluate(params):
        w1,b1,w2,b2,w3,b3 = [v.reshape(shape) for v, shape in zip(
            torch.split(params, [math.prod(s) for s in shapes]), shapes)]
        total = 0.
        for batch, prob in zip(rows.split(256), weights.split(256)):
            samples = torch.cat([batch, batch[:, ids]])
            target = samples[:, 37:]
            x = bench.rec.inputs(samples)
            h1 = torch.tanh(fun.linear(x, w1, b1))
            h2 = torch.tanh(fun.linear(h1, w2, b2))
            y = fun.linear(h2, w3, b3).squeeze(-1)
            cost = fun.smooth_l1_loss(y, target, beta=.25, reduction="none").mean(-1)
            dist = fun.softmax(target/.18, dim=1)
            cost += .10*fun.kl_div(fun.log_softmax(y/.18, dim=1), dist, reduction="none").sum(-1)
            loss = cost.dot(prob.repeat(2))
            if params.requires_grad:
                loss.backward()
            total += loss.item()
        return total

    center = evaluate(theta.requires_grad_())
    grad = theta.grad.detach()
    theta = theta.detach()
    norm = grad.norm().item()
    if not math.isfinite(norm) or norm <= 0:
        raise ValueError("Check numerical precision before normalizing the gradient")
    step = theta.norm().item() * 1.e-4
    print('center',center,'grad',norm,'step',step,flush=True)
    stats = dict(scans=len(rows), parameters=len(theta), weight_l2=theta.norm().item(),
                 grad_l2=norm, step_l2=step, loss=center, sha256=hashlib.sha256(original).hexdigest())
    direction = grad / norm
    # Fixed multiples along one line, without choosing new weights on reserved tracks.
    profile = []
    for factor in (-10, -6, -4, -3, -2, -1, 0, 1, 2, 4):
        point = theta + factor * step * direction
        value = center if not factor else evaluate(point)
        profile.append([factor * .01, value])
        print(factor, value, flush=True)
        if factor == -1:
            stats["down"] = value
            tensors = torch.split(point, [math.prod(shape) for shape in shapes])
            values = [v.reshape(s).tolist() for v, s in zip(tensors, shapes)]
            trial = [json.loads(original)[0], list(zip(values[::2], values[1::2]))]
            (bench.OUT/"probe-down.json").write_text(json.dumps(trial, separators=(",", ":")))
        if factor == 1:
            stats["up"] = value
    stats["profile_pct"] = profile
    stats["directional_slope"] = (stats["up"]-stats["down"])/(2*step)
    assert original == checkpoint.read_bytes()
    print(stats)
    (bench.OUT/"gradient.json").write_text(json.dumps(stats, indent=2)+"\n")
    if args.validate:
        os.environ.update(KE_PHYSICS_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
        bench.evaluate("probe", bench.VALID, {"probe": bench.OUT/"probe-down.json"}, 6)


if __name__ == "__main__":
    main()
