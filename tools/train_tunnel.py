"""Distill a privileged lane teacher into a causal 1-D lidar encoder with short memory."""
import argparse
import csv
import json
from math import pi
from pathlib import Path

import torch
from torch import nn

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT/"examples/scenes"
PILOT = EXAMPLES/"two_wheels_tunnel.kscene.graph"
OUTPUT = ROOT/"outputs/route/tunnel"
HISTORY = 5


class Encoder(nn.Module):
    def __init__(self):
        super().__init__()
        self.c1 = nn.Conv1d(2, 8, 5, 2, 2)
        self.c2 = nn.Conv1d(8, 8, 5, 2, 2)
        self.project = nn.Linear(128+3, 32)
        self.memory = nn.GRU(32, 32, batch_first=True)
        self.readout = nn.Linear(32, 4)

    def forward(self, scans, motion):
        n, seq = scans.shape[:2]
        h = torch.relu(self.c1(scans.flatten(0,1)))
        h = torch.relu(self.c2(h)).reshape(n, seq, -1)
        h = torch.tanh(self.project(torch.cat((h, motion), dim=-1)))
        features, _ = self.memory(h)
        return self.readout(features)


def generate(n, steps=HISTORY):
    """Ray cast local arcs. Only the teacher sees lateral error, heading, curvature and width."""
    def rand(scale=1.):
        return (torch.rand(n,1)*2-1)*scale
    t = torch.arange(steps)[None,:] - (steps-1)/2
    width = .705+rand(.195)
    taper = rand(.16)*(torch.rand(n,1)<.33)
    speed = .11+rand(.075)
    ds = (speed+torch.randn(n,steps)*.015).clamp(0,.215)
    ds = ds * (torch.rand(n,1)>.09)
    half = (width+taper*speed*t).clamp(.46,.96)
    curve = (rand(.76)+t*speed*rand(.65)).clamp(-.94,.94)
    angle = rand(.30)+t*rand(.054)
    offset = (rand(.175)+t*speed*angle.sin()).clamp(-.24,.24)
    pitch = (rand(.215)+.07*torch.randn(n,steps)).clamp(-.36,.36)
    yaw = angle-angle.roll(1,dims=1)+curve*ds/(1-curve*offset)
    yaw[:,0] = ds[:,0] = 0.
    motion = torch.stack((pitch*3, ds*5, yaw*5), dim=2)
    az = torch.linspace(-pi/2,pi/2,61)
    # Lidar on a tilting body. Intersect rays with both offset walls.
    co, si = angle.cos()[...,None], angle.sin()[...,None]
    x0 = -.595*pitch[...,None]*co
    z0 = offset[...,None]-.595*pitch[...,None]*si
    rx, rz = torch.sqrt(1-pitch[...,None]**2)*az.cos(), -az.sin()
    dx, dz = rx*co-rz*si, rx*si+rz*co
    k = curve[...,None]
    a = -.5*k*(dx*dx+dz*dz)
    dist = torch.full_like(a, 12.)
    for sign in (-1., 1.):
        w = sign*half[...,None]
        slope = sign*taper[...,None]
        b = dz-k*(x0*dx+z0*dz)-slope*dx
        c = z0-.5*k*(x0*x0+z0*z0)-w+.5*k*w*w-slope*x0
        disc = b*b-4*a*c
        root = disc.clamp_min(0).sqrt()
        for denom in (-b-root, -b+root):
            r = 2*c/denom
            dist = torch.where((disc>0)&(r>.15)&(r<dist),r,dist)
    dist = dist*(1+.012*torch.randn_like(dist))
    drop = torch.rand(n,1,1)**2*.53
    valid = (torch.rand_like(dist)>drop)&(dist<2.1)&(dist>=.15)
    scans = torch.stack((torch.where(valid,dist-1,0.),valid.float()), dim=2)
    labels = torch.stack((offset*6,angle*4,curve,(half-.65)*4),dim=2)
    return scans, motion, labels


def train(args):
    torch.set_num_threads(2)
    torch.manual_seed(args.seed)
    model = Encoder()
    if args.init:
        data = json.loads(args.init.read_text())
        model.load_state_dict({k:torch.tensor(v) for k,v in data["state"].items()})
    lr = .0005 if args.init else .003
    optim = torch.optim.AdamW(model.parameters(),lr=lr)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optim,args.steps,eta_min=lr/15)
    valid = generate(640)
    args.out.mkdir(exist_ok=True,parents=True)
    best = float("inf")
    with (args.out/"history.csv").open("w") as log:
        writer = csv.writer(log)
        writer.writerow(("step","loss","offset_cm","heading_deg","curvature","half_width_cm"))
        for it in range(args.steps+1):
            if it%100 == 0 or it==args.steps:
                with torch.no_grad():
                    err = model(*valid[:2]) - valid[2]
                    score = float(err.square().mean())
                    metrics = (err[:,-1].abs().mean(0)*torch.tensor([100/6,45/pi,1.,25.])).tolist()
                    writer.writerow([it,score,*metrics])
                    log.flush()
                    print(it,round(score,5),*[round(v,3) for v in metrics],flush=True)
                    if score < best:
                        best = score
                        state = {k:v.tolist() for k,v in model.state_dict().items()}
                        tmp = args.out/"encoder.tmp"
                        tmp.write_text(json.dumps(dict(state=state,step=it,seed=args.seed,history=HISTORY),
                                                  separators=(",",":"),allow_nan=False))
                        tmp.replace(args.out/"encoder.json")
            if it == args.steps:
                break
            x, motion, y = generate(96)
            pred = model(x, motion)
            loss = ((pred-y).square()*torch.tensor([2.,1.6,.7,.45])).mean()
            optim.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(),2.)
            optim.step()
            schedule.step()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=OUTPUT/"synthetic")
    parser.add_argument("--init",type=Path)
    parser.add_argument("--seed",type=int,default=2081)
    parser.add_argument("--steps",type=int,default=2300)
    train(parser.parse_args())
