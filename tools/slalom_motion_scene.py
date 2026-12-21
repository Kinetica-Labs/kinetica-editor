"""Make a separate Kinetica scene with a passive forecast node and the evaluated steering policy."""
import json
import os
from pathlib import Path
import runpy
import shutil

from graph_algebra import Graph
import collect_slalom_motion as data

BASE = data.bench.rec.SCENE
SCRIPTS = data.bench.rec.FOLDER
WORKER = BASE.parents[2]/"clients/python/kinetica/node_worker.py"
STICK = BASE.parents[2]/"plugins/virtual_stick/nodes/stick.py"
WIRES = ((1, 3), (16, 0), (22, 0), (22, 1), (22, 4), (22, 2),
         (26, 0), (26, 1), (17, 0), (17, 1))


def forecast_graph(interactive=False):
    graph = json.loads(BASE.with_suffix(".kscene.graph.json").read_bytes())
    sig = runpy.run_path(str(WORKER))["signature"]((SCRIPTS/"forecast.py").read_text())
    graph["nodes"].append(dict(id=27, name="Прогноз движения · 0,5 с", type="code", object=0,
                               x=1750, y=-880, file="forecast.py", properties={}, hidden=[],
                               inputs=sig["names"], outputs=sig["outputs"],
                               returns=sig["returns"], channels=sig["channels"]))
    for i, (source, port) in enumerate(WIRES):
        graph["wires"].append({"from": source, "out": port, "to": 27, "in": i})
    if interactive:
        node = next(n for n in graph["nodes"] if n["id"] == 17)
        next(n for n in graph["nodes"] if n["id"] == 18).update(x=2200, y=-375)
        stick = dict(id=28, name="Виртуальный джойстик", type="code", object=0,
                     x=1740, y=-375, file="stick.py", properties={}, hidden=[])
        graph["nodes"].append(stick)
        for n, script in ((node, Path(__file__).with_name("slalom_interactive.py")), (stick, STICK)):
            spec = runpy.run_path(str(WORKER))["signature"](script.read_text())
            n.update(inputs=spec["names"], **{k: spec[k] for k in ("outputs", "channels", "returns")})
        for w in graph["wires"]:
            if w["from"] == 17:
                w["from"] = 28
        for i in range(2):
            graph["wires"].append({"from":17, "out":i, "to":28, "in":i})
    Graph.read(graph)
    return graph


def make_scene(folder, interactive=False):
    folder.mkdir(parents=True, exist_ok=True)
    dest = folder/"two_wheels_motion.kscene"
    graph = forecast_graph(interactive)
    scripts = dest.with_suffix(".kscene.graph")
    if any(f.exists() for f in (dest, scripts, dest.with_suffix(".kscene.graph.json"))):
        raise FileExistsError(f"Keep existing scene intact. Choose a new folder: {folder}")
    scripts.mkdir()
    for n in graph["nodes"]:
        if n["type"] == "code" and n["id"] != 28:
            shutil.copyfile(SCRIPTS/n["file"], scripts/n["file"])
    if interactive:
        (scripts/"student.py").rename(scripts/"policy.py")
        shutil.copyfile(BASE.parent/"two_wheels_challenge.kscene.graph"/"navigate.py", scripts/"navigate.py")
        shutil.copyfile(Path(__file__).with_name("slalom_interactive.py"), scripts/"student.py")
        shutil.copyfile(STICK, scripts/"stick.py")
    shutil.copyfile(data.MODEL, scripts/"network.json")
    shutil.copyfile(SCRIPTS/"forecast.json", scripts/"forecast.json")
    model_dir = os.path.relpath(BASE.parent.parent/"models", folder)
    dest.write_text(BASE.read_text().replace("../models/", Path(model_dir).as_posix()+"/"))
    dest.with_suffix(".kscene.graph.json").write_text(json.dumps(graph, ensure_ascii=False, indent=2)+"\n")
    return dest


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=data.OUT/"scene")
    parser.add_argument("--interactive", action="store_true", help="Enable lidar detours and live MLP inspection")
    args = parser.parse_args()
    print(make_scene(args.out, args.interactive))
