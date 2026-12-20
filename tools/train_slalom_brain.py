"""Distil a two-axis driver on sampled lidar rings and randomized route errors."""
import argparse
import json
from pathlib import Path

import train_slalom_coverage as coverage


def train(dest, transformer=False):
    import torch
    from torch import nn
    import numpy as np
    torch.manual_seed(528)
    torch.set_num_threads(1)
    # Split by whole course before generating controls. No validation route in fitting.
    train_rings, valid_rings = [], []
    for index, rows in enumerate(coverage.load_samples("teacher")):
        (valid_rings if index % 16 == 15 else train_rings).append(rows[:, :36])
    train_rings, valid_rings = [torch.tensor(np.concatenate(part), dtype=torch.float32)
                                for part in (train_rings, valid_rings)]
    print("rings", len(train_rings), len(valid_rings), flush=True)
    bearings = torch.arange(36)*torch.pi/18
    c, s = bearings.cos(), bearings.sin()

    class Driver(nn.Module):
        def __init__(self):
            super().__init__()
            # One directional attention head, with learned alignment and proximity scales.
            self.query = nn.Parameter(torch.tensor([3., 1.]))
            self.head = nn.Sequential(nn.Linear(40, 32), nn.Tanh(), nn.Linear(32, 16), nn.Tanh(),
                                      nn.Linear(16, 2), nn.Tanh())

        def forward(self, ring, state):
            error = state[:, 0:1]*1.6
            alignment = c*error.cos()+s*error.sin()
            weights = (alignment*self.query[0]+ring*self.query[1]).softmax(1)
            return self.head(torch.cat((ring*weights, state), dim=1))

    class TransformerDriver(nn.Module):
        """Each of twelve tokens sees three adjacent lidar rays, bearing and vehicle state."""
        def __init__(self):
            super().__init__()
            self.embed = nn.Linear(9, 8)
            self.qkv = nn.Linear(8, 24)
            self.projection = nn.Linear(8, 8)
            self.expand = nn.Linear(8, 12)
            self.contract = nn.Linear(12, 8)
            self.readout = nn.Linear(8, 1)
            self.head = nn.Sequential(nn.Linear(16, 32), nn.Tanh(), nn.Linear(32, 16), nn.Tanh(),
                                      nn.Linear(16, 2), nn.Tanh())

        def forward(self, ring, state):
            angles = torch.stack((c[::3], s[::3]),1).expand(len(ring), -1, -1)
            tokens = torch.cat((ring.roll(1,1).reshape(-1,12,3), angles,
                                state[:,None,:].expand(-1,12,-1)),2)
            x = self.embed(tokens)
            q, k, v = self.qkv(nn.functional.layer_norm(x, (8,))).chunk(3,2)
            a = (q @ k.transpose(1,2) / 8**.5).softmax(2)
            x = x + self.projection(a @ v)
            x = x + self.contract(self.expand(nn.functional.layer_norm(x, (8,))).tanh())
            return self.head(torch.cat((self.readout(x).squeeze(2), state),1))

    def sample(n, rings):
        # Teacher: slow for a bend, brake near the end and leave steering authority.
        error, distance, speed = (2*torch.rand(3, n)-1)
        error *= torch.tensor([1.6, .36, .12, .035])[torch.randint(4, (n,))]
        last = (torch.rand(n) > .48)
        distance = torch.where(last, distance.abs()**2*.65, .65)
        distance[torch.rand(n) > .85] = .65
        backward = (distance < .3) & (torch.rand(n) < .36)
        distance[backward] *= -1
        speed *= .55
        speed[n//2:] *= .2
        # Rotate the goal-centred lidar rings into robot coordinates.
        ring = rings[torch.randint(len(rings), (n,))]
        shift = (error*18/torch.pi).round().long()
        ring = ring.gather(1, (torch.arange(36)-shift[:,None]) % 36)
        ring[:n//12] = 0
        state = torch.stack((error/1.6, distance/.65, speed/.55, last.float()), 1)
        obstacle = (ring * (c*error[:,None].cos()+s*error[:,None].sin()).clamp(min=0)**6).amax(1)
        turn = (2.8*error).clamp(-.85, .85)
        drive = torch.where(last, (distance.abs()*1.2-.45*speed*distance.sign()).clamp(0,.51), .43)
        drive *= distance.sign()*error.cos().relu()**6*(1.-.82*turn.abs())
        drive *= 1.-.34*((obstacle-.54)/.33).clamp(0,1)
        return ring, state, torch.stack((.96*drive/.55, turn/.92),1)

    model = TransformerDriver() if transformer else Driver()
    optimizer = torch.optim.Adam(model.parameters(),lr=.004 if transformer else .008)
    steps = 6500 if transformer else 8000
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer,steps,eta_min=.00008)
    valid = sample(8192, valid_rings)
    for step in range(steps):
        ring, state, labels = sample(160 if transformer else 320, train_rings)
        error = model(ring, state)-labels
        loss = error.square().mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
        schedule.step()
        if (step+1)%1000 == 0 or step+1 == steps:
            with torch.no_grad():
                err = (model(*valid[:2])-valid[2]).abs()
                print(step+1, "axis MAE",err.mean(0).tolist(), "max",err.amax(0).tolist(),flush=True)
    def weights(layer):
        return [layer.weight.tolist(), layer.bias.tolist()]

    net = {"layers": [weights(l) for l in model.head if isinstance(l, nn.Linear)]}
    if transformer:
        net.update({name: weights(layer) for name, layer in model.named_children() if isinstance(layer, nn.Linear)})
    else:
        net["query"] = model.query.tolist()
    with torch.no_grad():
        x, state, _ = valid
        net["check"] = [x[0].tolist(),state[0].tolist(),model(x[:1],state[:1])[0].tolist()]
    dest.write_text(json.dumps(net,separators=(",",":"))+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("dest",type=Path)
    parser.add_argument("--transformer", action="store_true")
    args = parser.parse_args()
    train(args.dest, args.transformer)
