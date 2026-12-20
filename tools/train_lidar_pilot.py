"""Distill a local waypoint and clearance controller on synthetic lidar sequences."""
import argparse
import math
from pathlib import Path

import numpy as np
import torch
from torch import nn

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "examples/scenes/depz/depz_lidar_pilot.kscene.graph/model.npz"


class Pilot(nn.Module):
    def __init__(self):
        super().__init__()
        self.c1 = nn.Conv1d(2, 8, 5, 2, 2)
        self.c2 = nn.Conv1d(8, 8, 5, 2, 2)
        self.memory = nn.GRU(128, 12, batch_first=True)
        self.h1 = nn.Linear(16, 24)
        self.h2 = nn.Linear(24, 16)
        self.stick = nn.Linear(16, 2)

    def forward(self, scans, state):
        features = self.c2(self.c1(scans.flatten(0, 1)).relu()).relu()
        h, _ = self.memory(features.reshape(*scans.shape[:2], 128))
        x = self.h1(torch.cat([h, state], -1)).tanh()
        return self.stick(self.h2(x).tanh()).tanh()


def generate(n, steps=5):
    """Cast into random walls and posts. Only supervision sees the undamaged scan."""
    def random(low, high):
        return torch.rand(n, 1, 1) * (high-low) + low

    t = torch.arange(1-steps, 1).reshape(1, -1, 1) / 5.5
    speed = random(-.04, .62)
    yaw = t * random(-1.05, 1.05)
    angle = torch.linspace(math.pi/2, -math.pi/2, 61) + yaw
    x, z = speed*t, speed*t*yaw*.5
    dx, dz = angle.cos(), angle.sin()
    ranges = torch.full_like(angle, 15.)
    for side in (-1, 1):
        slant = random(-.6, .6)
        d = (random(.36, 3.6)-side*z+slant*x) / (side*dz-slant*dx)
        ranges = torch.where((d >= .15) & (d < ranges), d, ranges)
    # A finite barrier perpendicular to travel and a round obstacle.
    d = (random(.27, 2.3)-x) / dx
    hit = (z + d*dz - random(-1.5, 1.5)).abs() < random(.13, .95)
    ranges = torch.where(hit & (d >= .15) & (d < ranges), d, ranges)
    px, pz = random(.36, 2.) - x, random(-1.6, 1.6) - z
    disc = random(.09, .35)**2 - (px*dz-pz*dx)**2
    d = px*dx + pz*dz - disc.clamp_min(0.).sqrt()
    ranges = torch.where((disc > 0) & (d >= .15) & (d < ranges), d, ranges)

    bearing = random(-1., 1.) * random(0., 1.8)
    error = (bearing-yaw).clamp(-1., 1.)
    distance = (random(.12, .88)-t*speed).clamp_max(1.)
    state = torch.cat((error, distance, speed.expand_as(error),
                       random(-.55, .55).expand_as(error)), -1)
    # A soft corridor. Slow for frontal returns and steer away from close flanks.
    local = angle-yaw
    lateral = ranges*local.sin()
    ahead = ranges*local.cos()
    risk = ((.90 + .24*speed - ahead)/.49).clamp(0, 1) * ((.52-lateral.abs())/.19).clamp(0, 1)
    brake = risk.amax(-1, keepdim=True)
    avoid = (risk * (lateral/.25).clamp(-1, 1))
    correction = -.68 * (avoid.amax(-1, keepdim=True) + avoid.amin(-1, keepdim=True))
    turn = (2.8*error + correction).clamp(-.85, .85)
    throttle = (.84*distance).clamp_max(.54) * error.cos()**6 * (1-.82*turn.abs()) * (1-brake)
    target = torch.cat([throttle, turn], -1)

    noisy = ranges * (1 + .016*torch.randn_like(ranges))
    valid = (noisy >= .15) & (noisy < 12.) & (torch.rand_like(noisy) > random(0., .42)**2)
    # Include partial occlusion lasting a fraction of a second.
    gap = (torch.rand(n, steps, 1) < .14) & (local.abs() < random(.15, .68))
    valid &= ~gap
    proximity = torch.where(valid, (1-noisy/3.).clamp_min(0.), 0.)
    return torch.stack([proximity, valid.float()], 2), state, target


def train(steps, seed, destination):
    torch.set_num_threads(2)
    torch.manual_seed(seed)
    model = Pilot()
    opt = torch.optim.AdamW(model.parameters(), lr=.004)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, steps, eta_min=.00035)
    check = generate(512)
    for step in range(1, steps+1):
        scans, state, target = generate(96)
        error = model(scans, state) - target
        loss = 3*error[..., 0].square().mean() + error[..., 1].square().mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
        schedule.step()
        if step % 250 == 0 or step in (1, steps):
            with torch.no_grad():
                err = (model(*check[:2])-check[2]).abs().mean((0, 1))
                print(step, "validation MAE", *err.tolist(), flush=True)
    np.savez(destination, **{k: v.numpy() for k, v in model.state_dict().items()})


@torch.no_grad()
def compare_history(weights):
    """Hold weights and scenes fixed, omit past scans or mask the latest front sector."""
    torch.set_num_threads(2)
    model = Pilot()
    with np.load(weights) as data:
        model.load_state_dict({k: torch.from_numpy(data[k]) for k in data})
    torch.manual_seed(9127)
    errors = []
    for _ in range(16):
        scans, state, truth = generate(256)
        for blind in (False, True):
            if blind:
                scans[:, -1, :, 20:41] = 0.
            for context in (1, 5):
                prediction = model(scans[:, -context:], state[:, -context:])[:, -1]
                errors.append((truth[:, -1]-prediction).abs().mean(0))
    means = torch.stack(errors).reshape(16, 2, 2, 2).mean(0)
    for label, rows in zip(("normal", "masked"), means):
        for context, row in zip((1, 5), rows):
            print(label, context, "scans MAE", *row.tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=2500)
    parser.add_argument("--seed", type=int, default=2607)
    parser.add_argument("--out", type=Path, default=DEST)
    parser.add_argument("--compare-history", action="store_true", help="evaluate existing weights only")
    args = parser.parse_args()
    if args.compare_history:
        compare_history(args.out)
    else:
        train(args.steps, args.seed, args.out)
