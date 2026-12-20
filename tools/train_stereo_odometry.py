"""Compare causal stereo odometry corrections on disjoint Kinetica layouts."""
import argparse
import csv
from copy import deepcopy
from pathlib import Path
from typing import NamedTuple

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from collect_stereo_odometry import OUT


class Observations(NamedTuple):
    images: torch.Tensor     # B,T,rigs,2 channels,H,W
    visual: torch.Tensor     # B,T,rigs,dx/dz/dyaw/inlier fraction
    observed: torch.Tensor   # B,T,dx/dz/dyaw/pitch/pitch rate


def load(folder, layouts):
    rows = []
    for seed in layouts:
        for friction in (1.05, .12):
            path = folder/f"scene-{seed}-{friction:.2f}.npz"
            with np.load(path, allow_pickle=False) as data:
                if (data["seed"] != seed or data["friction"] != friction or
                        data["mask"] != "lr1-valid-mean" or data["dt"] != .1):
                    raise ValueError(f"Incompatible measurements: {path}")
                rows.append([data[key] for key in (*Observations._fields, "labels")])
    images, visual, observed, labels = [torch.from_numpy(np.stack(column)).float() for column in zip(*rows)]
    if not all(t.isfinite().all() for t in (images, visual, observed, labels)):
        raise ValueError("Non-finite samples")
    rigs = visual.size(2)
    if rigs not in (1, 2) or images.size(2) != rigs*2:
        raise ValueError("Expected depth and support for each stereo rig")
    return Observations(images.unflatten(2, (rigs, 2)), visual, observed), labels


def geometry(images):
    """Masked finite differences of normalized inverse depth. No edges into unknown space."""
    depth, support = images.unbind(3)
    valid = support >= .20
    gx = (depth[..., 1:] - depth[..., :-1]) * (valid[..., 1:] & valid[..., :-1])
    gy = (depth[..., 1:, :] - depth[..., :-1, :]) * (valid[..., 1:, :] & valid[..., :-1, :])
    change = (depth[:, 1:] - depth[:, :-1]) * (valid[:, 1:] & valid[:, :-1])
    # In a pinhole view of a plane inverse depth is affine. A second
    # difference vanishes there even when the plane is tilted.
    curvature = (gx[..., 1:]-gx[..., :-1]) * (valid[..., 2:] & valid[..., 1:-1] & valid[..., :-2])
    return torch.stack((depth, support, F.pad(gx, (0, 1))*4, F.pad(gy, (0, 0, 0, 1))*4,
                        F.pad(curvature.abs(), (1, 1))*4,
                        torch.cat((torch.zeros_like(depth[:, :1]), change), dim=1)*8), dim=3)


def perturb(batch, mode, seed):
    """Pair all models on the same faults, applied only on the measurement side."""
    rng = torch.Generator().manual_seed(seed)
    images, visual, observed = (x.clone() for x in batch)
    n, steps = observed.shape[:2]
    if mode in ("noise", "mixed"):
        observed += torch.randn(observed.shape, generator=rng)*torch.tensor([.001, .0002, .002, .006, .02])
        observed[:, :, 2] += torch.randn((n, 1), generator=rng)*.001
        depth, support = images.unbind(3)
        depth.add_(torch.randn(depth.shape, generator=rng)*.008).clamp_(0, 1)
        depth.masked_fill_(support == 0, 0.)
        residual = torch.randn(visual[..., :3].shape, generator=rng)*torch.tensor([.002, .002, .003])
        visual[..., :3] += residual*(visual[..., 3:] > 0)
    # Additional encoder over-read is a controlled fault on top of the two
    # physical friction settings. Never scale the independent axle labels.
    if mode in ("slip", "mixed"):
        for i in range(n):
            start = int(torch.randint(steps//5, steps//2, (), generator=rng))
            observed[i, start:start+16, :2] *= 1.15 + .35*torch.rand((), generator=rng)
    if mode in ("blind", "mixed"):
        for i in range(n):
            start = int(torch.randint(steps//4, steps//2, (), generator=rng))
            # Archived dual-rig runs had a staggered blackout. The first
            # frame back cannot supply motion without a preceding image.
            for rig in range(images.size(2)):
                offset = 5*rig
                images[i, start+offset:start+12, rig] = 0.
                visual[i, start+offset:start+13, rig] = 0.
    return Observations(images, visual, observed)


class Corrector(nn.Module):
    """Same shared camera encoder and residual head with optional 16-value memory."""
    def __init__(self, features, recurrent, rigs=1):
        super().__init__()
        self.features = features
        self.encoder = nn.Sequential(
            nn.Conv2d(6 if features else 2, 8, 3, 2, 1), nn.SiLU(),
            nn.Conv2d(8, 12, 3, 2, 1), nn.SiLU(),
            nn.Conv2d(12, 8, 3, 2, 1), nn.SiLU(), nn.Flatten(),
            nn.Linear(8*2*4, 8), nn.Tanh())
        self.fuse = nn.Sequential(nn.Linear((8+4)*rigs+5, 32), nn.SiLU())
        self.memory = nn.GRU(32, 16, batch_first=True) if recurrent else None
        self.head = nn.Linear(48 if recurrent else 32, 3)
        # Start with the unmodified odometry rather than a random drift.
        nn.init.zeros_(self.head.weight)
        nn.init.zeros_(self.head.bias)
        self.register_buffer("scale", torch.tensor([.06, .01, .08, .08, .4]))
        self.register_buffer("limit", torch.tensor([.032, .012, .012]))

    def forward(self, batch):
        images, visual, observed = batch
        n, steps, rigs = images.shape[:3]
        channels = geometry(images) if self.features else images
        encoded = self.encoder(channels.flatten(0, 2)).reshape(n, steps, rigs, 8)
        encoded = encoded * (images[:, :, :, 1].sum((-1, -2)) > 0).unsqueeze(-1)
        evidence = visual[..., 3:]
        difference = (visual[..., :3]-observed[:, :, None, :3])/self.limit
        cues = torch.cat((difference.clamp(-2, 2)*(evidence > 0), evidence), -1)
        x = self.fuse(torch.cat((encoded.flatten(2), cues.flatten(2), observed/self.scale), -1))
        if self.memory is not None:
            # Each batch element is a whole independent run, with zero initial state.
            memory, _ = self.memory(x)
            x = torch.cat((x, memory), -1)
        return observed[..., :3]+self.limit*self.head(x).tanh()


def positions(delta):
    """Integrate body-frame increments in the start frame, using the previous yaw."""
    dx, dz, turn = delta.unbind(-1)
    heading = F.pad(turn.cumsum(1)[:, :-1], (1, 0))
    c, s = heading.cos(), heading.sin()
    return torch.stack((dx*c-dz*s, dx*s+dz*c), -1).cumsum(1)


def error(pred, label):
    return torch.linalg.vector_norm(positions(pred)-positions(label), dim=-1)


MODES = ("base", "noise", "slip", "blind", "mixed")


def fixed_fusion(batch):
    """A non-learned baseline using the same visual motion observations, without a map."""
    raw = batch.observed[..., :3]
    delta = batch.visual[..., :3]-raw.unsqueeze(2)
    use = (batch.visual[..., 3] > 0) & (delta[..., :2].norm(dim=-1) < .045) & (delta[..., 2].abs() < .028)
    return raw+(delta*use.unsqueeze(-1)).sum(2)*raw.new_tensor([.10, .10, .04])


def fit(model, train, valid, epochs):
    opt = torch.optim.AdamW(model.parameters(), lr=.003)
    best, saved = float("inf"), None
    holdout = [perturb(valid[0], mode, 804) for mode in MODES]
    for epoch in range(epochs):
        model.train()
        sample = perturb(train[0], MODES[epoch % len(MODES)], 9000+epoch)
        pred = model(sample)
        loss = F.smooth_l1_loss((pred-train[1])/model.limit, torch.zeros_like(pred), beta=.1)
        # Penalize accumulation on a short horizon as well as individual samples.
        loss = loss + .15*error(pred, train[1]).mean()
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), 1.)
        opt.step()
        if (epoch+1) % 10 == 0 or epoch+1 == epochs:
            model.eval()
            with torch.no_grad():
                score = torch.stack([error(model(x), valid[1]).mean() for x in holdout]).mean().item()
            if score < best:
                best, saved = score, deepcopy(model.state_dict())
    if saved is None:
        raise ValueError("No finite validation result")
    model.load_state_dict(saved)
    return model.eval()


@torch.no_grad()
def compare(models, test, path):
    obs, truth = test
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["condition", "model", "position_mean_cm", "position_p95_cm", "end_mean_cm",
                         "fault_draws", "best_draw_cm", "worst_draw_cm"])
        for mode in MODES:
            draws = 1 if mode == "base" else 16
            runs = {}
            for seed in range(2511, 2511+draws):
                x = perturb(obs, mode, seed)
                predictions = {"wheel_imu": x.observed[..., :3], "fixed_fusion": fixed_fusion(x)}
                predictions.update({name: model(x) for name, model in models.items()})
                for name, pred in predictions.items():
                    runs.setdefault(name, []).append(100*error(pred, truth))
            for name, samples in runs.items():
                errors = torch.stack(samples)
                by_draw = errors.mean(dim=(1, 2))
                metrics = (errors.mean(), errors.quantile(.95), errors[..., -1].mean(),
                           draws, by_draw.min(), by_draw.max())
                writer.writerow([mode, name, *(round(float(m), 4) for m in metrics)])
                print(mode, name, *(f"{m:.2f}" for m in metrics))


def run(folder, epochs):
    torch.set_num_threads(3)
    train = load(folder, range(101, 107))
    valid = load(folder, (107, 108))
    models = {}
    for name, features, recurrent in (("cnn", False, False), ("geometry", True, False),
                                      ("geometry_gru", True, True)):
        torch.manual_seed(51)
        model = fit(Corrector(features, recurrent, rigs=train[0].images.size(2)), train, valid, epochs)
        models[name] = model
        torch.save(model.state_dict(), folder/f"{name}.pt")
    compare(models, load(folder, (109, 110)), folder/"metrics.csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=OUT)
    parser.add_argument("--epochs", type=int, default=150)
    args = parser.parse_args()
    run(args.folder, args.epochs)
