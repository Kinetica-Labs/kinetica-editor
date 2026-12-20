"""Run matched slalom layouts against a frozen student and the planning teacher."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import subprocess

from distill_slalom import STUDENT, WORK, rollout

SCENE = STUDENT.parent.with_suffix("")
OUT = WORK / "transfer"
LAYOUTS = ("original", "shifted", "goal", "mirror", "reflected", "same-side")
SEEDS = (21, 22, 23)


def transform(text, layout):
    """Move each collider, its top trim and its end marker as one rigid object."""
    if layout not in LAYOUTS:
        raise ValueError(layout)
    seen = set()
    current = None
    output = []
    for line in text.splitlines(keepends=True):
        obj = re.match(r"  object id (\d+)\b", line)
        if obj:
            current = int(obj[1])
        if line.startswith("  shape ") and (current == 16 or current in range(63, 72)):
            seen.add(current)
            prefix, pose = line.split(" position ")
            x, y, z, tail = pose.split(" ", 3)
            if current == 16:
                if layout in ("goal", "reflected"):
                    z = f"{-float(z):g}"
            elif layout == "shifted":
                offset = (.35, -.30, .25)[(current - 63) // 3]
                x = f"{float(x)+offset:g}"
            elif layout in ("mirror", "reflected") or (layout == "same-side" and 66 <= current <= 68):
                z = f"{-float(z):g}"
            line = f"{prefix} position {x} {y} {z} {tail}"
        output.append(line)
    if seen != {16, *range(63, 72)}:
        raise ValueError("Expected the target and three slalom walls with trim")
    return "".join(output)


def export(layout):
    # Each copy can be opened independently in the editor.
    scene = OUT / f"slalom_{layout}.kscene"
    source = SCENE.read_text(encoding="utf-8")
    texture = "../models/ur5e/studio-floor.png"
    link = Path(os.path.relpath(SCENE.parent / texture, OUT)).as_posix()
    scene.write_text(transform(source, layout).replace(texture, link), encoding="utf-8")
    directory = scene.with_suffix(".kscene.graph")
    directory.mkdir(exist_ok=True)
    shutil.copyfile(STUDENT.parent.with_suffix(".graph.json"), directory.with_suffix(".graph.json"))
    for name in ("student.py", "fusion.py", "balance.py", "network.json"):
        shutil.copyfile(STUDENT.parent / name, directory / name)
    return scene


def evaluate(task):
    layout, model, seed = task
    opts = ["--student"] if model == "student" else []
    course = OUT / f"slalom_{layout}.kscene"
    if seed == SEEDS[0]:
        opts.append("--trace")
    try:
        raw = rollout(seed, "--course", course, *opts)
    except subprocess.CalledProcessError as error:
        raise RuntimeError(f"Evaluation failed for {task}") from error
    *trace, report = raw.splitlines()
    if trace:
        path = []
        for row in map(json.loads, trace):
            x, _, z = row["fix"]
            path.append([row["frame"], round(x, 5), round(z, 5)])
        (OUT / f"{layout}-{model}-{seed}.json").write_text(json.dumps(path))
    return dict(layout=layout, model=model, seed=seed, **json.loads(report))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    weights = STUDENT.with_name("network.json")
    checksum = sha256(weights.read_bytes()).hexdigest()
    for layout in LAYOUTS:
        export(layout)
    tasks = [(layout, model, seed) for layout in LAYOUTS for model in ("student", "teacher")
             for seed in SEEDS]
    results = []
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for row in pool.map(evaluate, tasks):
            if sha256(weights.read_bytes()).hexdigest() != checksum:
                raise RuntimeError("Weights changed during evaluation")
            print(row["layout"], row["model"], row["seed"], row["status"],
                  row["gates"], round(row["time_s"], 2), flush=True)
            results.append(row)
    (OUT / "results.json").write_text(json.dumps({"sha256": checksum, "runs": results}, indent=2)+"\n")


if __name__ == "__main__":
    main()
