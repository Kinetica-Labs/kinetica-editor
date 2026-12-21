"""Distil a signed travel request and heading error into two normalized stick axes."""
import argparse
import json
from pathlib import Path


def train(dest):
    import torch
    from torch import nn
    torch.manual_seed(123)
    torch.set_num_threads(1)
    model = nn.Sequential(nn.Linear(2, 24), nn.Tanh(), nn.Linear(24, 16), nn.Tanh(),
                          nn.Linear(16, 2), nn.Tanh())
    optimizer = torch.optim.Adam(model.parameters(), lr=.009)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, 6000, eta_min=.0001)

    def sample(n):
        # Include turns in both directions and heavily sample the near-straight regime.
        data = 2*torch.rand(n, 2)-1
        data[:n//2, 1] *= .24
        demand, angle = data.T
        angle = 1.6*angle
        turn = (2.8*angle).clamp(-.85, .85)
        speed = .46*demand*angle.cos().relu()**6*(1.-.82*turn.abs())
        return data, torch.stack((speed,turn), dim=1)

    for _ in range(6000):
        x, y = sample(384)
        error = model(x)-y
        loss = (error.square()*torch.tensor([4., 1.])).mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
    with torch.no_grad():
        x, y = sample(32768)
        err = (model(x)-y).abs()
        print("validation MAE", err.mean(0).tolist(), "max", err.amax(0).tolist())
        params = [[m.weight.tolist(), m.bias.tolist()] for m in model if isinstance(m, nn.Linear)]
        dest.write_text(json.dumps(params, separators=(",", ":"))+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("dest", type=Path)
    train(parser.parse_args().dest)
