"""Train a causal lidar attention filter on sensor recordings, keeping entire routes separate."""
import importlib.util
import json
from pathlib import Path
import random

ROOT = Path(__file__).resolve().parents[1]
BRAIN = ROOT / "examples/scenes/two_wheels_brain.kscene.graph"
OUT = ROOT / "build/brain-check/history"
LOGS = ROOT / "build/distill/local"
spec = importlib.util.spec_from_file_location("history", BRAIN / "lidar_history.py")
history = importlib.util.module_from_spec(spec)
spec.loader.exec_module(history)


def degrade(scan, rng):
    # Extra range jitter, missing arcs and isolated short returns after floor filtering.
    ranges = [r*(1+rng.gauss(0,.015)) if r>0 else r for r in scan["ranges"]]
    n = len(ranges)
    for _ in range(2):
        start = rng.randrange(n)
        for d in range(rng.randint(12,38)):
            ranges[(start+d)%n] = -1.
    if rng.random() < .45:
        ranges[rng.randrange(n)] = rng.uniform(.4,2.5)
    return dict(sample_ns=scan["sample_ns"], ranges=ranges)


def batches(routes, noisy, seed, support=None):
    import numpy as np
    import torch
    data, labels = [], []
    for route in routes:
        for cm in (2,25):
            rng = random.Random(seed+route*100+cm)
            window = history.Window(6)
            with (LOGS/f"teacher-{route}-{cm}.jsonl").open() as log:
                for line in log:
                    if '"scan"' not in line:
                        continue
                    row = json.loads(line)
                    args = row["attitude"], row["pos_x"], row["pos_z"]
                    scan = row["scan"]
                    ref = history.capture(scan, *args)
                    observed = degrade(scan,rng) if noisy else scan
                    aligned = window.push(observed, *args)
                    if not aligned:
                        continue
                    # Pad unavailable history with masked keys, including at startup.
                    a = np.zeros((36,18,10),dtype=np.float32)
                    a[:,:,1] = -1
                    for i in range(36):
                        a[i,:3*len(aligned)] = list(history.candidates(aligned,i))
                    data.append(a)
                    labels.append(history.project(ref[-1],ref))
                    if support is not None:
                        support.append(history.fresh_support(observed,*args))
    return torch.from_numpy(np.stack(data)), torch.tensor(labels,dtype=torch.float32)


def predict(weights, x):
    logits = (x @ weights).masked_fill(x[...,1]<0, -float("inf"))
    return (logits.softmax(-1)*x[...,0]).sum(-1)


def fit(data, width):
    import torch
    x, y = data
    x = x[:,:,:3*width].flatten(0,1)
    y = y.flatten()
    rng = torch.Generator().manual_seed(901)
    weights = torch.zeros(10,requires_grad=True)
    optimizer = torch.optim.Adam([weights], lr=.045)
    for step in range(900):
        ids = torch.randint(len(y),(512,),generator=rng)
        loss = (predict(weights,x[ids])-y[ids]).square().mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    return dict(width=width,weights=weights.detach().tolist())


def train():
    import torch
    torch.set_num_threads(1)
    OUT.mkdir(parents=True,exist_ok=True)
    models = {}
    for noisy, variants in [(True,[("B",1),("D",6)]),(False,[("C",6)])]:
        data = batches(range(100,110), noisy, 174)
        print("recordings", noisy, len(data[1]), flush=True)
        for name,width in variants:
            model = fit(data,width)
            models[name] = model
            (OUT/f"{name}.json").write_text(json.dumps(model)+"\n")
            print(name, model,flush=True)
        del data
    # Same coefficients as D. A current, corroborated near hit takes priority.
    (OUT/"E.json").write_text(json.dumps(dict(models["D"],guard=True))+"\n")
    evaluate()


def evaluate():
    import torch
    torch.set_num_threads(1)
    models = {name:json.loads((OUT/f"{name}.json").read_text()) for name in "BCDE"}
    results = []
    for noisy in (False,True):
        support = []
        x,y = batches(range(200,203), noisy, 984, support)
        for name in "ABCDE":
            preds = x[:,:,1,0] if name=="A" else predict(
                torch.tensor(models[name]["weights"]),x[:,:,:3*models[name]["width"]])
            if name == "E":
                preds = torch.maximum(preds, torch.tensor(support))
            error = 4*(preds-y).abs()
            row = dict(name=name,extra_noise=noisy,scans=len(y),mae_m=error.mean().item(),
                       rmse_m=error.square().mean().sqrt().item(),
                       false_clear=float(((preds<.5)&(y>.75)).sum())/max(1,int((y>.75).sum())))
            results.append(row)
            print(row,flush=True)
    (OUT/"replay.json").write_text(json.dumps(results,indent=2)+"\n")
    # A new obstacle spans 33 rays. Record its first appearance and removal.
    steps = {}
    for name,model in models.items():
        filt = history.LidarHistory(model)
        steps[name] = []
        for i in range(18):
            ranges = [-1.]*360
            if 6 <= i < 12:
                ranges[164:197] = [.805]*33
            scan = dict(sample_ns=i*181818182,ranges=ranges)
            out = filt.step(scan,(1.,0.,0.,0.),0.,0.)
            steps[name].append(4*(1-out[0]))
    (OUT/"step.json").write_text(json.dumps(steps,indent=2)+"\n")


if __name__ == "__main__":
    train()
