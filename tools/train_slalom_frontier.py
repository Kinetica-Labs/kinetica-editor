"""Train passage estimates on partially scanned rooms. Full geometry is used only for labels."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import runpy

import numpy as np
from scipy.ndimage import label, distance_transform_edt
from skimage.graph import MCP_Geometric

ROOT = Path(__file__).resolve().parents[1]
NODE = ROOT / "examples/scenes/two_wheels_frontier.kscene.graph"
OBS = runpy.run_path(str(NODE/"passages.py"))
RAYS = np.arange(360)*np.pi/180
OFFSETS = np.rint(np.stack((np.cos(RAYS),np.sin(RAYS)))[:,:,None]*np.arange(1,119)).astype(int)


def room(seed):
    rng = np.random.default_rng(seed)
    world = np.zeros((155,103), bool)
    world[[0,-1],:] = True
    world[:,[0,-1]] = True
    start = (int(rng.integers(13,28)),int(rng.integers(16,87)))
    goal = (int(rng.integers(99,144)),int(rng.integers(12,91)))
    for x in range(41,130,34):
        x += rng.integers(-6,6)
        bottom = rng.integers(0,38) if rng.random() < .7 else 0
        top = rng.integers(max(bottom+14,60),103) if bottom < 20 or rng.random() < .6 else 103
        world[x:x+3,bottom:top] = True
        if rng.random() < .55:
            side = bottom if rng.random() < .5 else top-1
            world[x:x+rng.integers(12,34),side:side+2] = True
    for _ in range(5):
        x,z = rng.integers([31,1],[140,92])
        world[x:x+rng.integers(3,23),z:z+rng.integers(3,21)] = True
    possible = distance_transform_edt(~world) > 5
    if not possible[goal]:
        return []
    groups, _ = label(possible)
    if groups[start] != groups[goal]:
        return []
    # Stub the 360-ray scanner at the same 10 cm resolution as navigation.
    xs, zs = OFFSETS + np.array(start)[:,None,None]
    xs = xs.clip(0,world.shape[0]-1)
    zs = zs.clip(0,world.shape[1]-1)
    ranges = world[xs,zs].argmax(axis=1)
    valid = world[xs,zs].any(axis=1)
    rows = np.arange(len(RAYS))[valid]
    returns = np.zeros_like(world)
    returns[xs[rows,ranges[valid]], zs[rows,ranges[valid]]] = True
    danger = distance_transform_edt(~returns) <= 5
    observed = np.zeros_like(world)
    mask = (np.arange(xs.shape[-1]) < (ranges[:,None]-2)) & valid[:,None]
    mask[:,50:] = False
    observed[xs[mask],zs[mask]] = True
    observed[start] = True
    safe = set(zip(*np.where(observed & ~danger)))
    blocked = set(zip(*np.where(danger)))
    # Can the robot reach the goal through the new area without retreating through
    # the explored core? One cell of overlap joins the frontier to the unknown.
    unknown = possible & (distance_transform_edt(observed) <= 1.)
    cost, _ = MCP_Geometric(np.where(unknown,1.,np.inf), fully_connected=False).find_costs([goal])
    components, _ = label(unknown)
    examples = []
    for p in OBS["candidates"](start,goal,safe,blocked):
        if not unknown[p]:
            continue
        success = np.isfinite(cost[p])
        # For failures approximate the out-and-back cost of exploring a cul-de-sac.
        reach = 0.
        if not success:
            x,z = np.where(components == components[p])
            reach = min(50., np.hypot(x-p[0],z-p[1]).max())
        row = OBS["features"](start,goal,p,safe,blocked)
        examples.append(row+[float(success),cost[p]/100 if success else 0.,2*reach/100])
    return examples


def train(dest, count, jobs, device):
    with ProcessPoolExecutor(jobs) as workers:
        rows = list(workers.map(room,range(count),chunksize=16))
    import torch
    from torch import nn
    torch.set_num_threads(1)
    torch.manual_seed(392)
    def samples(parts):
        return torch.tensor([v for part in parts for v in part],dtype=torch.float32,device=device)
    train, test = samples(rows[:count*4//5]), samples(rows[count*4//5:])
    print("Train and held-out examples",len(train),len(test),flush=True)
    if len(train)<100 or len(test)<20:
        raise ValueError("Too few passages")
    net = nn.Sequential(nn.Linear(16,24),nn.Tanh(),nn.Linear(24,12),nn.Tanh(),nn.Linear(12,3)).to(device)
    opt = torch.optim.Adam(net.parameters(),lr=.004)
    for epoch in range(65):
        for ix in torch.randperm(len(train),device=device).split(192):
            data = train[ix]
            y = data[:,16:]
            z = net(data[:,:16])
            loss = nn.functional.binary_cross_entropy_with_logits(z[:,0],y[:,0])
            loss += 3.*(((z[:,1]-y[:,1])**2)*y[:,0] + ((z[:,2]-y[:,2])**2)*(1.-y[:,0])).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    with torch.no_grad():
        y = test[:,16:]
        z = net(test[:,:16])
        passed = y[:,0].bool()
        p = torch.sigmoid(z[:,0])
        report = dict(train=len(train),test=len(test),split=count*4//5,rooms=count,
                      fraction_open=y[:,0].mean().item(),
                      brier=((p-y[:,0])**2).mean().item(),
                      prior_brier=((train[:,16].mean()-y[:,0])**2).mean().item(),
                      distance_mae_m=10*(z[passed,1].relu()-y[passed,1]).abs().mean().item(),
                      probe_mae_m=10*(z[~passed,2].relu()-y[~passed,2]).abs().mean().item())
        print(report)
        weights = [[layer.weight.tolist(),layer.bias.tolist()] for layer in net if isinstance(layer,nn.Linear)]
        saved = dict(layers=weights,metrics=report)
        dest.write_text(json.dumps(saved,separators=(",",":"),allow_nan=False)+"\n")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--rooms",type=int,default=3200)
    cli.add_argument("--jobs",type=int,default=4)
    cli.add_argument("--device",default="cpu",choices=["cuda","cpu"])
    cli.add_argument("--out",type=Path,default=NODE/"model.json")
    args = cli.parse_args()
    train(args.out,args.rooms,args.jobs,args.device)
