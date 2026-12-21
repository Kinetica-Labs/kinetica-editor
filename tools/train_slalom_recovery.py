"""Compare demonstrations and on-policy corrections under paired physical variations."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
import itertools
import json
import math
import random
import re
import runpy

from slalom_grid import target_values
import train_slalom_memory as mem

local = mem.local
OUT = local.d.ds.WORK / "recovery" / "symmetric"
PATTERNS = tuple(map("".join, itertools.product("+-", repeat=3)))
TRAIN = dict(enumerate(PATTERNS*2, 600))
VALID = dict(enumerate(("+++", "---", "+-+", "-+-", "++-", "--+"), 700))
TEST = dict(enumerate(PATTERNS*2, 800))
SCENE = local.SCENE.with_name("two_wheels_recovery.kscene")
FOLDER = SCENE.with_suffix(".kscene.graph")
KINDS = ("demo", "mixed")
EPOCHS = 50


def condition(seed, pattern=None):
    """Independent variations, balanced so both noise bands visit all gate patterns."""
    rng = random.Random(seed*73)
    index = seed % 100
    cm = (3, 8, 14, 20)[(index%4+2*(index//8))%4]
    if pattern is None:
        pattern = {**TRAIN, **VALID, **TEST}[seed]
    return dict(seed=seed, pattern=pattern, cm=cm,
                x=round(rng.uniform(-.35, .04), 4), z=round(rng.uniform(-.35, .35), 4),
                yaw_deg=round(rng.uniform(-8, 8), 3),
                body=round(rng.uniform(.90, 1.10), 4), wheel=round(rng.uniform(.9, 1.10), 4),
                friction=round(rng.uniform(.85, 1.22), 4),
                gaps=[round(rng.uniform(1.55, 1.95), 4) for _ in range(3)],
                latency_ms=rng.randrange(4), lidar_pct=round(rng.uniform(1., 3.), 2))


def scene(seed, config=None):
    c = condition(seed) if config is None else config
    source = local.d.noisy_scene(local.d.geometry(seed, c["pattern"]), c["cm"])
    yaw = math.radians(c["yaw_deg"])
    s, co = math.sin(yaw), math.cos(yaw)
    result = []
    current = None
    for line in source.splitlines(keepends=True):
        match = re.match(r"  object id (\d+)\b", line)
        if match:
            current = int(match[1])
        if line.startswith("  shape ") and current in (2, 3, 4, 22, 23, *range(63, 72)):
            words = line.split()
            x, z = float(words[7]), float(words[9])
            if current in (2, 3, 4, 22, 23):
                # Compose the start pose with all top-level mounts. Child poses stay local.
                x, z = c["x"]+co*x+s*z, c["z"]-s*x+co*z
                words[12] = str(c["yaw_deg"])
            else:
                gate, part = divmod(current-63, 3)
                sign = 1. if c["pattern"][gate] == "+" else -1.
                tip = 2.27-c["gaps"][gate]
                if part == 2:
                    z = sign*(tip-.06)
                else:
                    words[5] = f"{2.27+tip:.4f}"
                    z = sign*(tip-2.27)/2
            words[7], words[9] = f"{x:.7f}", f"{z:.7f}"
            line = "  "+" ".join(words)+"\n"
        if line.startswith("  rigid ") and current in (2, 3, 4):
            if current == 2:
                line = line.replace("density 65 ", f"density {65*c['body']:.5f} ")
            else:
                line = line.replace("density 38 friction 1.05 ", f"density {38*c['wheel']:.5f} friction {c['friction']} ")
        line = line.replace("noise 1 seed 0", f"noise 1 seed {seed}")
        line = line.replace("latency_ms 0 ", f"latency_ms {c['latency_ms']} ")
        line = line.replace("accuracy_pct 2 ", f"accuracy_pct {c['lidar_pct']} ")
        result.append(line)
    return "".join(result)


def drive(task):
    seed, name, trace = task
    if trace and seed not in TRAIN:
        raise ValueError("Only training courses can provide demonstrations")
    args = ["--metrics", "--course", OUT/f"{seed}.kscene"]
    if name == "teacher":
        args.append("--fused")
    else:
        model = mem.BUNDLED["guard"] if name == "original" else OUT/f"{name}.json"
        args.extend(["--memory" if name == "original" else "--recovery", model])
    measure = not trace and name in (*KINDS, "soft", "guard")
    if trace or measure:
        args.append("--trace")
    raw = local.d.ds.rollout(seed, *args)
    if trace:
        (OUT/f"{name}-{seed}.jsonl").write_text(raw)
    lines = raw.splitlines()
    stats = json.loads(lines[-1])
    if measure:
        # Reduce the command stream immediately. Held-out scans are never saved for fitting.
        yaw = [json.loads(line)["velocity_command"][1] for line in lines[:-1]]
        changes = [abs(a-b) for a, b in zip(yaw, yaw[1:])]
        if changes:
            stats["yaw_step_rms"] = math.sqrt(sum(d*d for d in changes)/len(changes))
            stats["yaw_step_max"] = max(changes)
    print(name, seed, stats["status"], stats["gates"], round(stats["time_s"], 2),
          round(stats["error_m"], 3), flush=True)
    return dict(model=name, seed=seed, **stats)


def dump(name, obj):
    (OUT/f"{name}.json").write_text(json.dumps(obj, indent=2)+"\n")


def trials(suite, courses, names, jobs):
    dump(f"{suite}-conditions", [condition(s) for s in courses])
    for seed in courses:
        path = OUT/f"{seed}.kscene"
        text = scene(seed)
        if not path.exists() or path.read_text(encoding="utf-8") != text:
            path.write_text(text, encoding="utf-8")
    tasks = [(s, name, suite in ("train", "collect")) for s in courses for name in names]
    with ThreadPoolExecutor(jobs) as pool:
        rows = list(pool.map(drive, tasks))
    dump(f"{suite}-scores", rows)
    for name in names:
        print(suite, name, dict(Counter(row["status"] for row in rows if row["model"] == name)))
    return rows


def labels(task):
    seed, source = task
    if seed not in TRAIN or source not in ("teacher", "demo"):
        raise ValueError("Do not label a reserved trajectory")
    with (OUT/f"{source}-{seed}.jsonl").open() as file:
        return label_scans(file)


def label_scans(lines):
    """Accept an iterable so a caller can discard raw sensor records after each run."""
    import numpy as np
    policy = runpy.run_path(str(FOLDER/"student.py"))
    vectors = np.array(policy["VECTORS"])
    examples = []
    for line in lines:
        if '"scan"' not in line:
            continue
        r = json.loads(line)
        if "scan" not in r:
            continue
        dx, dz = r["goal"][0]-r["pos_x"], r["goal"][2]-r["pos_z"]
        distance, bearing = math.hypot(dx, dz), math.atan2(dz, dx)
        if distance < .65:
            continue
        hits = policy["points"](r["scan"]["ranges"], r["attitude"])
        if not hits:
            continue
        ring = policy["ring_of"](hits, bearing)
        scores = target_values(hits, bearing, distance, vectors)
        examples.append([*ring, min(1., distance/4.), *scores])
    if not examples:
        raise ValueError("No usable scans in training trace")
    return np.array(examples, dtype=np.float32)


def dataset(source, jobs):
    import numpy as np
    with ProcessPoolExecutor(jobs) as pool:
        data = np.concatenate(list(pool.map(labels, [(s, source) for s in TRAIN])))
    print(source, "scans", len(data), flush=True)
    np.save(OUT/f"{source}.npy", data, allow_pickle=False)


def inputs(rows):
    import torch
    n = 36
    ring = rows[:, :n]
    angles = torch.arange(n)*2*math.pi/n
    index = torch.arange(n)
    rolled = ring[:, (index[:, None]+index[None, :]) % n]
    extra = torch.stack((angles.cos(), -angles.sin()), dim=1)
    return torch.cat((rolled, extra.expand(len(rows), -1, -1), rows[:, None, n:n+1].expand(-1, n, -1)), dim=-1)


def fit_one(task):
    import numpy as np
    import torch
    name, seed = task
    def load(source):
        return torch.from_numpy(np.load(OUT/f"{source}.npy", allow_pickle=False))
    demo = load("teacher")
    own = load("demo") if name == "mixed" else demo
    def draw(gen):
        return torch.cat([x[torch.randint(len(x), (2048,), generator=gen)] for x in (demo, own)])
    fit_network(name, seed, OUT, draw)


def fit_network(name, seed, folder, draw):
    """Use the same network, loss, reflection and optimizer for both data samplers."""
    import torch
    from torch import nn
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    gen = torch.Generator().manual_seed(774)
    net = nn.Sequential(nn.Linear(39, 32), nn.Tanh(), nn.Linear(32, 16), nn.Tanh(), nn.Linear(16, 1))
    optimizer = torch.optim.AdamW(net.parameters(), lr=.004)
    losses = []
    for epoch in range(EPOCHS):
        if epoch == 38:
            optimizer.param_groups[0]["lr"] = .001
        rows = draw(gen)
        rows = rows[torch.randperm(len(rows), generator=gen)]
        flip = torch.rand(len(rows), generator=gen) < .5
        rows[flip, 1:36] = rows[flip, 1:36].flip(1)
        rows[flip, 38:] = rows[flip, 38:].flip(1)
        total = 0.
        for batch in rows.split(128):
            target = batch[:, 37:]
            optimizer.zero_grad()
            scores = net(inputs(batch)).squeeze(-1)
            # Smooth scores can retain two different navigable modes.
            loss = nn.functional.smooth_l1_loss(scores, target, beta=.25)
            distribution = torch.softmax(target/.18, dim=1)
            loss += .10 * nn.functional.kl_div(torch.log_softmax(scores/.18, dim=1),
                                              distribution, reduction="batchmean")
            loss.backward()
            optimizer.step()
            total += float(loss.detach())
        losses.append(total/math.ceil(len(rows)/128))
    weights = [[layer.weight.tolist(), layer.bias.tolist()] for layer in net if isinstance(layer, nn.Linear)]
    model = f"{name}-{seed}"
    (folder/f"{model}.json").write_text(json.dumps([0, weights], separators=(",", ":"))+"\n")
    (folder/f"{model}-loss.json").write_text(json.dumps(losses, indent=2)+"\n")
    print(model, "training loss", round(losses[0], 4), round(losses[-1], 4), flush=True)


def train(name, jobs):
    dataset("teacher" if name == "demo" else "demo", jobs)
    with ProcessPoolExecutor(min(len(mem.STARTS), jobs)) as pool:
        list(pool.map(fit_one, [(name, seed) for seed in mem.STARTS]))


def rank(rows, validation=VALID):
    """Lexicographic choice based exclusively on closed-loop validation."""
    if sorted(r["seed"] for r in rows) != sorted(validation):
        raise ValueError("Ranking requires one complete validation suite")
    return (sum(r["status"] in ("collision", "fall") for r in rows),
            -sum(r["status"] == "finish" for r in rows),
            -sum(r["gates"] for r in rows), sum(r["time_s"] for r in rows))


def select(name, jobs):
    models = [f"{name}-{s}" for s in mem.STARTS]
    rows = trials(f"choose-{name}", VALID, models, jobs)
    ranks = {m: rank([r for r in rows if r["model"] == m]) for m in models}
    winner = min(models, key=ranks.get)
    print("selected", winner, ranks[winner], flush=True)
    raw = (OUT/f"{winner}.json").read_bytes()
    (OUT/f"{name}.json").write_bytes(raw)
    dump(f"{name}-choice", dict(selected=winner, ranks=ranks))


def read(name):
    return json.loads((OUT/f"{name}.json").read_bytes())


def controls(jobs):
    """With the better validation checkpoint fixed, isolate the two steering changes."""
    ranks = {}
    for name in KINDS:
        choice = read(f"{name}-choice")
        ranks[name] = choice["ranks"][choice["selected"]]
    base = min(KINDS, key=ranks.get)
    _, layers = read(base)
    dump("comparison", dict(base=base))
    for name, mode in (("soft", 2), ("guard", 1)):
        (OUT/f"{name}.json").write_text(json.dumps([mode, layers], separators=(",", ":"))+"\n")
    rows = trials("controls", VALID, [base, "soft", "guard"], jobs)
    scored = {m: rank([r for r in rows if r["model"] == m]) for m in (base, "soft", "guard")}
    winner = min(scored, key=scored.get)
    dump("comparison", dict(base=base, selected=winner, ranks=scored))
    print("frozen model", winner, scored[winner], flush=True)


def install():
    # Always use the same validation course for the scene, independently of scores.
    winner = read("comparison")["selected"]
    if winner not in (*KINDS, "guard", "soft"):
        raise ValueError("Unknown deployment candidate")
    weights = (OUT/f"{winner}.json").read_bytes()
    mixed = (OUT/"mixed.json").read_bytes()
    check = runpy.run_path(str(FOLDER/"student.py"))["check_network"]
    check(json.loads(weights))
    if check(json.loads(mixed))[0] != 0:
        raise ValueError("Expected the unguarded mixed policy")
    SCENE.write_text(scene(700), encoding="utf-8")
    (FOLDER/"network.json").write_bytes(weights)
    (FOLDER/"mixed.json").write_bytes(mixed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("record", "demo", "collect", "mixed", "controls",
                                         "install", "reference", "test", "all"))
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    OUT.mkdir(exist_ok=True, parents=True)
    jobs = args.jobs
    for stage in ("record", "demo", "collect", "mixed", "controls", "reference", "test"):
        if args.stage not in (stage, "all"):
            continue
        if stage == "record":
            trials("train", TRAIN, ["teacher", "original"], jobs)
        elif stage in KINDS:
            train(stage, jobs)
            select(stage, jobs)
        elif stage == "collect":
            trials("collect", TRAIN, ["demo"], jobs)
        elif stage == "controls":
            controls(jobs)
        elif stage == "reference":
            trials("reference", TEST, ["teacher", "original"], jobs)
        elif stage == "test":
            if "selected" not in read("comparison"):
                parser.error("freeze the comparison on validation first")
            trials("test", TEST, [*KINDS, "soft", "guard"], jobs)
    if args.stage == "install":
        install()


if __name__ == "__main__":
    main()
