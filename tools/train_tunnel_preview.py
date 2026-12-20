"""Fit a turn preview to the frozen tunnel convolutions using synthetic lidar scans."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import torch

from train_tunnel import PILOT, Encoder

STEP = .30


def examples(rng, n):
    """Cast a roof lidar against two piecewise linear boundaries of a random road."""
    def uniform(a, b):
        return rng.uniform(a, b, (n, 1))

    # Signed arc length, with zero at the axle and 10 cm segments.
    s = np.arange(-4, 26)[None, :]*.1
    mid = s[:, 1:]-.05
    k = uniform(-.92, .92)
    ramp = np.clip(.5+(mid-uniform(-.3, 1.45))/uniform(.12, .8), 0., 1.)
    turns = k*np.where(uniform(0, 1) < .5, ramp, 1.-ramp)
    waves = uniform(-.5, .5)+uniform(.1, .95)*np.sin(mid*uniform(.3, 2.6)+uniform(-np.pi, np.pi))
    curvature = np.where(uniform(0, 1) < .50, turns, waves).clip(-1., 1.)

    def integral(y):
        a = np.column_stack((np.zeros(n), .1*np.cumsum(y, axis=1)))
        return a-a[:, 4:5]

    yaw = integral(curvature)+uniform(-.16, .16)
    tangent = .5*(yaw[:, :-1]+yaw[:, 1:])
    width = np.clip(uniform(.43, .86)+uniform(-.18, .18)*s, .42, .91)
    offset = uniform(-.10, .10)
    pitch = uniform(-.21, .21)
    x = integral(np.cos(tangent))+offset*np.sin(yaw[:, 4:5])+.595*pitch
    z = integral(np.sin(tangent))-offset*np.cos(yaw[:, 4:5])
    azimuth = np.linspace(-np.pi/2, np.pi/2, 61)[None, :]
    dx, dz = np.sqrt(1.-pitch**2)*np.cos(azimuth), -np.sin(azimuth)
    ranges = np.full((n, 61), np.inf)
    for sign in (-1, 1):
        bx = x-sign*width*np.sin(yaw)
        bz = z+sign*width*np.cos(yaw)
        for j in range(bx.shape[1]-1):
            px, pz = bx[:, j:j+1], bz[:, j:j+1]
            u, v = bx[:, j+1:j+2]-px, bz[:, j+1:j+2]-pz
            det = dx*v-dz*u
            det[abs(det) < 1.e-10] = np.nan
            length, t = (px*v-pz*u)/det, (px*dz-pz*dx)/det
            near = (t >= 0) & (t <= 1) & (length > .15) & (length < ranges)
            ranges[near] = length[near]
    ranges *= 1.+.01*rng.normal(size=ranges.shape)
    valid = (ranges < 2.1) & (ranges >= .15) & (rng.random(ranges.shape) > uniform(0., 1.)**4*.25)
    scans = np.stack((np.where(valid, ranges-1., 0.), valid), axis=1)
    return scans, 3*pitch, yaw[:, 4:17:3]


def fit(out, count, seed):
    torch.set_num_threads(1)
    rng = np.random.default_rng(seed)
    raw = (PILOT/"encoder.json").read_bytes()
    model = Encoder()
    model.load_state_dict({k: torch.tensor(v) for k, v in json.loads(raw)["state"].items()})

    @torch.no_grad()
    def dataset(size):
        rows, targets = [], []
        for start in range(0, size, 256):
            scans, tilt, y = examples(rng, min(256, size-start))
            h = torch.relu(model.c1(torch.tensor(scans, dtype=torch.float32)))
            flat = torch.relu(model.c2(h)).flatten(1).numpy()
            rows.append(np.column_stack((flat, tilt, np.ones(len(y)))))
            targets.append(y)
        return np.vstack(rows), np.vstack(targets)

    x, y = dataset(count)
    # A separate linear readout for each distance. Never regularize the intercept.
    ridge = .0001*count*np.eye(x.shape[1])
    ridge[-1, -1] = 0.
    weights = np.linalg.solve(x.T@x+ridge, x.T@y)
    test, truth = dataset(2048)
    error = np.abs(np.degrees(test@weights-truth))
    out.mkdir(parents=True, exist_ok=True)
    with (out/"validation.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["distance_m", "mae_deg", "p95_deg"])
        for i, sample in enumerate(error.T):
            writer.writerow([round(STEP*i, 2), sample.mean(), np.percentile(sample, 95)])
    params = {"encoder": hashlib.sha256(raw).hexdigest(), "step_m": STEP,
              "weights": weights.T.round(9).tolist(), "seed": seed, "count": count}
    (out/"preview.json").write_text(json.dumps(params, separators=(",", ":"), allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int, default=16384)
    parser.add_argument("--seed", type=int, default=7119)
    args = parser.parse_args()
    fit(args.out, args.count, args.seed)
