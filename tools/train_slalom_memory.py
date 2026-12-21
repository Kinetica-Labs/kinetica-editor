"""Compare causal local policies on the same slalom recordings and physics courses."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
import json
from math import cos, hypot, sin
import runpy

import train_slalom_local as local

OUT = local.d.ds.WORK / "memory"
SCENE = local.SCENE.with_name("two_wheels_memory.kscene")
STUDENT = SCENE.with_suffix(".kscene.graph") / "student.py"
STARTS = (42, 137, 811)
LAGS = (0, 3, 6, 9)
WINDOW = 64
KINDS = {"history": 1, "gru": 2, "guard": 3}
BUNDLED = {name: STUDENT.with_name("network.json" if name == "guard" else f"{name}.json")
           for name in KINDS}
# One new layout per possible side sequence, reserved for the final comparison.
TRANSFER = dict(enumerate(("+++", "++-", "+-+", "+--", "-++", "-+-", "--+", "---"), 500))


def episodes(task):
    """Keep scans causal and never carry memory across a stop or a recording gap."""
    seed, cm, variant = task
    augment = seed in local.d.TRAIN
    if not augment and not (seed in local.d.VAL and variant == "teacher"):
        raise ValueError("Reserved course")
    policy = runpy.run_path(str(local.STUDENT))
    expert = runpy.run_path(str(local.TEACHER))
    weights = json.loads(local.ev.ROBUST.read_bytes())
    obs = policy["Observer"]()
    scan = last = None
    segments = []
    segment = []
    with (local.OUT / f"{variant}-{seed}-{cm}.jsonl").open() as file:
        for line in file:
            row = json.loads(line)
            if "frame" not in row:
                break
            q = row["attitude"]
            if "scan" in row:
                scan = row["scan"]
                hits = expert["points"](scan["ranges"], q)
            if not scan:
                continue
            dt = (row["frame"] - last)/60 if last is not None else 0.
            last = row["frame"]
            obs.step(scan, q, dt)
            dx, dz = row["goal"][0]-row["pos_x"], row["goal"][2]-row["pos_z"]
            if not 0 < dt <= .1 or obs.age > .55 or hypot(dx, dz) < .65:
                if segment:
                    segments.append(segment)
                    segment = []
                continue
            if segment and last - segment[-1][0] < 4:
                continue
            course = expert["infer"](expert["features"](dx, dz, hits), weights)
            # Vary a heading bias smoothly throughout a sequence, never shuffle its frames.
            offsets = [0.]
            if augment:
                offsets.append(.5*sin(.037*last + seed + cm))
            samples = []
            for offset in offsets:
                yaw = obs.yaw + offset
                x = policy["features"](dx, dz, obs.hits, yaw, row["speed_mps"], obs.rate)
                error = policy["wrap"](course-yaw)
                turn = max(-.85, min(.85, 2.8*error))
                y = [max(0., cos(error))**6*(1-.82*abs(turn)), turn/.85]
                samples.append(x+y)
                if augment:
                    mx, my = local.mirror(x, y)
                    samples.append(mx+my)
            segment.append((last, samples))
    if segment:
        segments.append(segment)
    return [seq for segment in segments for seq in zip(*(s for _, s in segment))]


def windows(data, history):
    import torch
    batches, masks = [], []
    for seq in data:
        xy = torch.tensor(seq)
        if history:
            indices = torch.arange(len(seq))
            stack = [xy[(indices-lag).clamp_min(0), :16] for lag in LAGS]
            xy = torch.cat([*stack, xy[:, 16:]], dim=1)
        # Give the GRU up to 16 prior frames before scoring each new chunk.
        for start in range(0, len(seq), WINDOW-16):
            lo = max(0, start-16)
            part = xy[lo:start+WINDOW-16]
            batches.append(torch.nn.functional.pad(part, (0, 0, 0, WINDOW-len(part))))
            masks.append([start-lo <= i < len(part) for i in range(WINDOW)])
    xy = torch.stack(batches)
    return xy[:, :, :-2].contiguous(), xy[:, :, -2:], torch.tensor(masks)


def model(kind):
    from torch import nn
    if kind == "history":
        return nn.Sequential(nn.Linear(64, 24), nn.Tanh(), nn.Linear(24, 2))

    class Recurrent(nn.Module):
        def __init__(self):
            super().__init__()
            self.state = nn.GRU(16, 16, batch_first=True)
            self.head = nn.Linear(16, 2)

        def forward(self, x):
            return self.head(self.state(x)[0])
    return Recurrent()


def export(kind, net):
    if kind == "history":
        pairs = [(layer.weight, layer.bias) for layer in (net[0], net[2])]
    else:
        cell = net.state
        pairs = [(cell.weight_ih_l0, cell.bias_ih_l0), (cell.weight_hh_l0, cell.bias_hh_l0),
                 (net.head.weight, net.head.bias)]
    return [KINDS[kind], [[w.tolist(), b.tolist()] for w, b in pairs]]


def fit_one(task):
    import torch
    kind, seed = task
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    net = model(kind)
    gen = torch.Generator().manual_seed(27)
    (x, y, mask), (vx, vy, keep) = torch.load(OUT / f"{kind}.pt", weights_only=True)
    optimizer = torch.optim.AdamW(net.parameters(), lr=.005)
    log = []
    best = float("inf")
    for epoch in range(1, 61):
        total = 0.
        for ix in torch.randperm(len(x), generator=gen).split(64):
            inputs = x[ix]
            inputs[:, :, 14::16] += .10*torch.randn(inputs[:, :, 14::16].shape, generator=gen)
            inputs[:, :, 15::16] += .10*torch.randn(inputs[:, :, 15::16].shape, generator=gen)
            optimizer.zero_grad()
            loss = torch.nn.functional.smooth_l1_loss(net(inputs)[mask[ix]], y[ix][mask[ix]], beta=.18)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)
            optimizer.step()
            total += float(loss.detach())*int(mask[ix].sum())
        with torch.no_grad():
            errors = (net(vx)[keep]-vy[keep]).abs().mean(0)
            score = float(errors.sum())
            stats = dict(epoch=epoch, loss=total/int(mask.sum()), score=score,
                         mae_mps=float(errors[0])*.4416, mae_rad_s=float(errors[1])*1.887)
            log.append(stats)
            if score < best:
                best = score
                winner = dict(seed=seed, parameters=sum(p.numel() for p in net.parameters()),
                              samples=int(mask.sum()), validation=int(keep.sum()), **stats)
                network = export(kind, net)
        if epoch in (1, 10, 30, 60):
            print(kind, seed, epoch, round(stats["loss"], 5), round(score, 5), flush=True)
    (OUT / f"{kind}-{seed}-curve.json").write_text(json.dumps(log, indent=2)+"\n")
    (OUT / f"{kind}-{seed}.json").write_text(json.dumps(network, separators=(",", ":"))+"\n")
    return winner


def fit(jobs):
    train = [(s, cm, "teacher") for s in local.d.TRAIN for cm in (2, 25)]
    train += [(s, 10, "small") for s in local.d.TRAIN]
    valid = [(s, cm, "teacher") for s in local.d.VAL for cm in (2, 25)]
    with ProcessPoolExecutor(jobs) as pool:
        sets = [[seq for rows in pool.map(episodes, tasks) for seq in rows] for tasks in (train, valid)]
    import torch
    torch.set_num_threads(1)
    kinds = ("history", "gru")
    for kind in kinds:
        torch.save([windows(data, kind == "history") for data in sets], OUT / f"{kind}.pt")
    with ProcessPoolExecutor(jobs) as pool:
        scores = {name: [pool.submit(fit_one, (name, seed)) for seed in STARTS] for name in kinds}
        for kind, futures in scores.items():
            rows = [f.result() for f in futures]
            (OUT / f"{kind}-training.json").write_text(json.dumps(rows, indent=2)+"\n")
            pick = min(rows, key=lambda row: row["score"])
            print(kind, pick, flush=True)
            (OUT / f"{kind}.json").write_bytes((OUT / f"{kind}-{pick['seed']}.json").read_bytes())


def course(seed, cm, mirrored):
    import re
    layout = seed % 1000
    patterns = {**local.d.VAL, **local.ev.SPLITS["fresh"], **TRANSFER}
    pattern = patterns[layout]
    if mirrored:
        pattern = pattern.translate(str.maketrans("+-", "-+"))
    scene = local.d.noisy_scene(local.d.geometry(layout, pattern), cm)
    if mirrored:
        # The random goal is independent of the signs of the gates.
        scene, count = re.subn(r"(  object id 16 .*\n  shape .* position \S+ \S+ )(\S+)",
                               lambda m: m[1]+f"{-float(m[2]):.4f}", scene)
        if count != 1:
            raise ValueError("Missing goal")
    return scene


def evaluate(task):
    seed, cm, mirrored, variant, path, bundled = task
    options = ["--metrics", "--course", path]
    if variant in ("local", "fused"):
        options.append("--"+variant)
    else:
        options.extend(("--memory", BUNDLED[variant] if bundled else OUT / f"{variant}.json"))
    row = json.loads(local.d.ds.rollout(seed, *options))
    print(variant, seed, cm, "mirror" if mirrored else "base", row["status"], row["gates"],
          round(row["time_s"], 2), round(row["error_m"], 3), flush=True)
    return dict(variant=variant, seed=seed, cm=cm, mirrored=mirrored, **row)


def run(stage, variants, jobs, bundled=False):
    mirror = stage == "mirror"
    courses = (401, 403) if mirror else local.ev.SPLITS["fresh"]
    cases = [(s+offset, cm) for cm in (10, 25) for offset in (0, 1000) for s in courses]
    if stage in ("validate", "restarts"):
        cases = [(s, cm) for s in local.d.VAL for cm in (2, 25)]
    elif stage == "transfer":
        cases = [(s, cm) for s in TRANSFER for cm in (10, 25)]
    tasks = []
    for seed, cm in cases:
        path = OUT / f"{stage}-{seed}-{cm}.kscene"
        path.write_text(course(seed, cm, mirror), encoding="utf-8")
        tasks.extend((seed, cm, mirror, v, path, bundled) for v in variants)
    with ThreadPoolExecutor(jobs) as pool:
        rows = list(pool.map(evaluate, tasks))
    for name in variants:
        stats = [row for row in rows if row["variant"] == name]
        (OUT / f"{name}-{stage}.json").write_text(json.dumps(stats, indent=2)+"\n")
        print(stage, name, len(stats), dict(Counter(row["status"] for row in stats)),
              "timeouts after all gates:",
              sum(r["status"] == "timeout" and r["gates"] == 3 for r in stats))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["fit", "validate", "restarts", "benchmark", "mirror",
                                          "transfer", "install"])
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--models", nargs="+", choices=[*KINDS, "local", "fused"])
    parser.add_argument("--bundled", action="store_true", help="evaluate shipped weights without training")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    if args.stage in ("fit", "restarts", "install") and (args.bundled or args.models):
        parser.error("weight selection is only available for evaluation")
    OUT.mkdir(exist_ok=True, parents=True)
    if args.stage == "fit":
        fit(args.jobs)
        guard = [KINDS["guard"], json.loads(local.STUDENT.with_name("network.json").read_bytes())]
        (OUT / "guard.json").write_text(json.dumps(guard, separators=(",", ":"))+"\n")
    elif args.stage == "restarts":
        run(args.stage, [f"{v}-{s}" for v in ("history", "gru") for s in STARTS], args.jobs)
    elif args.stage == "install":
        check = runpy.run_path(str(STUDENT))["check_network"]
        files = {name: (OUT / f"{name}.json").read_bytes() for name in KINDS}
        for name, raw in files.items():
            if check(json.loads(raw))[0] != KINDS[name]:
                raise ValueError(f"Wrong policy for {name}")
        for name, raw in files.items():
            BUNDLED[name].write_bytes(raw)
    else:
        run(args.stage, args.models or list(KINDS), args.jobs, args.bundled)


if __name__ == "__main__":
    main()
