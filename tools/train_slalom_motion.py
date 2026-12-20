"""Learn a causal half-second motion forecast. The frozen pilot still drives the robot."""
import argparse
import json

import numpy as np
import torch
from torch import nn

import collect_slalom_motion as data

OUT = data.OUT
DT = 1/60
STRIDE = 6
HORIZON = 30
SCALE = np.array([.2, .06, .8])


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def body_frame(dx, dz, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return dx*c+dz*s, dz*c-dx*s


def observations(obs, idx):
    """Only observations through idx. Each of five samples spans the preceding 100 ms."""
    w, x, y, z = obs[:, :4].T
    yaw = np.arctan2(2*(x*z-w*y), 1-2*(y*y+z*z))
    now = idx[:, None] - np.arange(4, -1, -1)*STRIDE
    past = now-STRIDE
    turn = wrap(yaw[now]-yaw[past])/(STRIDE*DT)
    phase = obs[:, 11]+obs[:, 8]
    roll = -.30*(phase[now]-phase[past])/(STRIDE*DT)
    features = np.stack([obs[now, 8]*12, obs[now, 9]*4, obs[now, 10]*2.5,
                         turn/2, roll*2.5, obs[now, 14]*2.5, obs[now, 15]/2], axis=-1)
    dx, dz = body_frame(obs[idx, 4]-obs[idx, 12], obs[idx, 5]-obs[idx, 13], yaw[idx])
    radius = np.hypot(dx, dz)
    div = np.maximum(.65, radius)
    target = np.stack([dx/div, dz/div, np.minimum(radius/.65, 1.)], axis=1)
    v = obs[idx, 10]
    a = turn[:, -1]*HORIZON*DT
    # Exact arc at constant forward speed and angular rate, including the straight limit.
    length = v*HORIZON*DT*np.sinc(a/(2*np.pi))
    baseline = np.stack([length*np.cos(a/2), length*np.sin(a/2), a], axis=1)
    return features, target, baseline, radius


def labels(ref, idx):
    dx, dz, da = (ref[idx+HORIZON]-ref[idx]).T
    return np.stack([*body_frame(dx, dz, ref[idx, 2]), wrap(da)], axis=1)


def dataset(split, version):
    batches = []
    for c in data.split(split):
        with np.load(OUT/(data.stem(c)+".npz"), allow_pickle=False) as f:
            obs, ref = f["observed"], f["reference"]
            if str(f["version"]) != version:
                raise ValueError("Inconsistent source version")
        idx = np.arange(30, len(obs)-HORIZON, 3 if split == "fit" else STRIDE)
        h, goal, cv, radius = observations(obs, idx)
        batches.append((h, goal, cv, radius, labels(ref, idx), idx+121,
                        np.full(len(idx), c["seed"]), np.full(len(idx), c["cm"])))
    return [np.concatenate(x) for x in zip(*batches)]


def inputs(ds, mode):
    h, goal = ds[:2]
    if mode == "current":
        h = h[:, -1:]
    if mode == "no_commands":
        h = h[:, :, :5]
    return torch.tensor(np.column_stack((h.reshape(len(h), -1), goal)), dtype=torch.float32)


def fit(ds, mode):
    torch.manual_seed(517)
    x = inputs(ds, mode)
    y = torch.tensor(ds[4]/SCALE, dtype=torch.float32)
    net = nn.Sequential(nn.Linear(x.shape[1], 48), nn.Tanh(), nn.Linear(48, 32),
                        nn.Tanh(), nn.Linear(32, 6))
    optimizer = torch.optim.AdamW(net.parameters(), lr=.003)
    losses = []
    for epoch in range(36):
        if epoch == 26:
            optimizer.param_groups[0]["lr"] = .0006
        total = 0.
        for idx in torch.randperm(len(x)).split(256):
            mean, spread = net(x[idx]).chunk(2, dim=-1)
            err = (mean-y[idx]).abs()
            # Warm start on the mean, then fit an independent Laplace scale per coordinate.
            spread = spread.clamp(-5., 2.)
            loss = err.mean() if epoch < 5 else (err*torch.exp(-spread)+spread).mean()
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += float(err.detach().sum())
        losses.append(total/y.numel())
    print(mode, len(x), "normalized train MAE", losses[0], losses[-1], flush=True)
    return net.eval(), losses


def forecast(net, ds, mode):
    with torch.no_grad():
        out = net(inputs(ds, mode)).numpy()
    return out[:, :3]*SCALE, np.exp(np.clip(out[:, 3:], -5., 2.))*SCALE


def residual(mean, y):
    return np.column_stack([mean[:, :2]-y[:, :2], wrap(mean[:, 2]-y[:, 2])])


def standardized(mean, scale, y):
    return np.max(np.abs(residual(mean, y))/scale, axis=1)


def calibrate(net, ds, mode):
    scores = standardized(*forecast(net, ds, mode), ds[4])
    return float(np.quantile(scores, .90, method="higher"))


def metrics(errors, half=None):
    r = np.linalg.norm(errors[:, :2], axis=1)*100
    a = np.abs(np.rad2deg(errors[:, 2]))
    m = dict(n=len(r), mean_cm=float(r.mean()), p95_cm=float(np.percentile(r, 95)),
             mean_deg=float(a.mean()), p95_deg=float(np.percentile(a, 95)))
    if half is not None:
        inside = (np.abs(errors) <= half).all(axis=1)
        width = np.linalg.norm(half[:, :2], axis=1)*100
        order = np.argsort(width)
        k = max(1, len(order)//4)
        m.update(coverage=float(inside.mean()), median_half_cm=float(np.median(width)),
                 median_half_deg=float(np.median(np.degrees(half[:,2]))),
                 confident_cm=float(r[order[:k]].mean()), uncertain_cm=float(r[order[-k:]].mean()))
    return m


def evaluate(net, q, mode, ds, name):
    mean, s = forecast(net, ds, mode)
    half = s*q
    errors = residual(mean, ds[4])
    scores = metrics(errors, half)
    for key, mask in (("near", ds[3] < .65), ("far", ds[3] >= .65)):
        if mask.any():
            scores[key] = metrics(errors[mask], half[mask])
    if name == "noise":
        for cm in data.LEVELS:
            mask = ds[-1] == cm
            scores[str(cm)] = metrics(errors[mask], half[mask])
    if mode == "history":
        np.savez_compressed(OUT/(name+"-forecast.npz"), predicted=mean, half=half,
                            truth=ds[4], baseline=ds[2], frame=ds[5], seed=ds[6], cm=ds[7])
    return scores


def run(phase):
    version = data.fingerprint()
    torch.set_num_threads(1)
    if phase in ("all", "fit"):
        train, cal = dataset("fit", version), dataset("calibrate", version)
        for mode in ("current", "no_commands", "history"):
            net, curve = fit(train, mode)
            q = calibrate(net, cal, mode)
            params = [[layer.weight.tolist(),layer.bias.tolist()] for layer in net if isinstance(layer, nn.Linear)]
            model = dict(mode=mode, version=version, parameters=params, scale=SCALE.tolist(),
                         horizon_frames=HORIZON, dt=DT, multiplier=q, history_mae=curve)
            (OUT/(mode+".json")).write_text(json.dumps(model, separators=(",", ":"))+"\n")
    if phase in ("all", "test"):
        results = {}
        for name in ("test", "noise"):
            ds = dataset(name, version)
            results[name] = {"constant": metrics(residual(ds[2], ds[4]))}
            for mode in ("current", "no_commands", "history"):
                artifact = json.loads((OUT/(mode+".json")).read_bytes())
                if artifact["version"] != version:
                    raise ValueError("Checkpoint and simulator version differ")
                layers = []
                for w, b in artifact["parameters"]:
                    layer = nn.Linear(len(w[0]),len(w))
                    layer.load_state_dict(dict(weight=torch.tensor(w),bias=torch.tensor(b)))
                    layers.extend([layer, nn.Tanh()])
                net = nn.Sequential(*layers[:-1]).eval()
                results[name][mode] = evaluate(net, artifact["multiplier"], mode, ds, name)
            print(name, {k: (r["mean_cm"], r["mean_deg"], r.get("coverage")) for k,r in results[name].items()})
        (OUT/"metrics.json").write_text(json.dumps(results, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", choices=("all", "fit", "test"), default="all", nargs="?")
    run(parser.parse_args().stage)
