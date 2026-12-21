"""Distil the stereo corridor teacher into a two-axis policy and export NumPy weights."""
import argparse
import csv
from pathlib import Path

import numpy as np
import torch
from torch import nn


class Pilot(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder = nn.Sequential(
            nn.Conv2d(2, 8, 4, 2, 1), nn.ReLU(),
            nn.Conv2d(8, 12, 4, 2, 1), nn.ReLU(),
            nn.Conv2d(12, 2, 4, 2, 1), nn.Tanh(), nn.Flatten())
        self.head = nn.Sequential(nn.Linear(64, 24), nn.Tanh(),
                                  nn.Linear(24, 8), nn.Tanh(), nn.Linear(8, 2))

    def forward(self, image):
        return self.head(self.encoder(image))

    def export(self, path):
        params = {}
        layers = (m for m in self.modules() if isinstance(m, (nn.Conv2d, nn.Linear)))
        for i, layer in enumerate(layers):
            params[f"w{i}"] = layer.weight.detach().numpy()
            params[f"b{i}"] = layer.bias.detach().numpy()
        np.savez(path, **params)


def samples(folder):
    batches = []
    for path in sorted(folder.glob("*.npz")):
        with np.load(path) as data:
            batches.append((data["images"], data["labels"]))
    if not batches:
        raise ValueError(f"No stereo samples in {folder}")
    images, labels = (torch.from_numpy(np.concatenate(column)).float() for column in zip(*batches))
    valid = (labels[:, 2] >= .35) & labels.isfinite().all(1) & images.isfinite().all((1, 2, 3))
    return images[valid], labels[valid]


def supervise(labels, cruise=None):
    """Use the teacher's desired cruise speed for curvature, without speed feedback."""
    aim = labels[:, 1]
    if cruise is None:
        speed = (.66 - .58 * aim.abs()).clamp(min=.36)
    else:
        if not .42 <= cruise <= 1.2:
            raise ValueError("Expected 0.42 <= cruise <= 1.2 m/s")
        # Slow smoothly as the opening moves away from the optical axis.
        # Recompute yaw rate at that speed so the requested radius stays unchanged.
        speed = .42 + (cruise - .42) / (1. + (aim / .29).square())
    turn = (2 * speed.clamp(min=.42) * aim.sin() / (.80 * 1.08)).clamp(-1, 1)
    return torch.stack((speed / 1.28, turn), 1)


def loss(output, target):
    return ((output - target).square() * output.new_tensor([4., 1.])).mean()


def corrupt(images, max_drop):
    """Keep half the views intact. Erase the same tiles from depth and support."""
    if max_drop == 0.:
        return images
    fraction = torch.rand((len(images), 1, 1, 1)).mul(2.).sub(1.).clamp_min(0.) * max_drop
    masked = images * (torch.rand_like(images[:, :1]) >= fraction)
    # A camera cutout below the runtime threshold is handled by the data gate.
    accepted = masked[:, 1:2].mean((2, 3), keepdim=True) >= .35
    return torch.where(accepted, masked, images)


def train(args):
    torch.set_num_threads(3)
    torch.manual_seed(args.seed)
    x, labels = samples(args.data)
    split = int(len(x) * .8)
    if split < 64:
        raise ValueError("Record at least 80 valid frames")
    # Split in time before generating any variations of the same observation.
    vx, vl = x[split:], labels[split:]
    x, labels = x[:split], labels[:split]
    for path in args.extra:
        extra, rows = samples(path)
        x, labels = torch.cat((x, extra)), torch.cat((labels, rows))
    target = supervise(vl, args.cruise)
    actions = supervise(labels, args.cruise)
    print(f"Training {len(x)}, validation {len(vx)}. Zero MAE {target.abs().mean(0).tolist()}", flush=True)
    model = Pilot()
    optimizer = torch.optim.AdamW(model.parameters(), lr=.003)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.epochs, eta_min=.00025)
    best = float("inf")
    with args.log.open("w", newline="") as file:
        log = csv.writer(file)
        log.writerow(["epoch", "loss", "val_loss", "val_throttle_mae", "val_turn_mae"])
        for epoch in range(1, args.epochs + 1):
            total = 0.
            for batch in torch.randperm(len(x)).split(64):
                error = loss(model(corrupt(x[batch], args.drop)), actions[batch])
                optimizer.zero_grad(set_to_none=True)
                error.backward()
                optimizer.step()
                total += error.item() * len(batch)
            schedule.step()
            with torch.no_grad():
                output = model(vx)
                score = loss(output, target).item()
                mae = (output - target).abs().mean(0).tolist()
                if score < best:
                    best = score
                    model.export(args.model)
            log.writerow([epoch, total / len(x), score, *mae])
            file.flush()
            if epoch == 1 or epoch % 10 == 0 or epoch == args.epochs:
                print(f"{epoch:3}  train {total/len(x):.6f}  val {score:.6f}  MAE {mae}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--extra", type=Path, action="append", default=[])
    parser.add_argument("--epochs", type=int, default=70)
    parser.add_argument("--seed", type=int, default=517)
    parser.add_argument("--drop", type=float, default=0., help="Maximum fraction of missing depth tiles")
    parser.add_argument("--cruise", type=float, help="Straight-line target in m/s for the sprint pilot")
    args = parser.parse_args()
    if not 0 <= args.drop <= 1 or args.epochs <= 0:
        parser.error("Expected 0 <= drop <= 1 and positive epochs")
    if args.cruise is not None and not .42 <= args.cruise <= 1.2:
        parser.error("Expected 0.42 <= cruise <= 1.2 m/s")
    train(args)
