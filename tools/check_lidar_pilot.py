"""Measure the learned joystick in isolated, closed-loop Kinetica runs."""
import argparse
import json
import math
import os
import tempfile
from pathlib import Path
from unittest.mock import patch

from ke_editor import EDITOR_DIR, hidden
from ke_graph_live import load

SCENE = Path(EDITOR_DIR) / "examples/scenes/depz/depz_lidar_pilot.kscene"
LAYOUTS = {"slalom": (0., 0.), "narrow": (.17, .12), "wide": (-.28, -.18),
           "barrier": (.53, 0.)}


def run(ed, layout, seconds, export, laps):
    ed.scene_open(file=str(SCENE))
    graph = load(Path(str(SCENE)+".graph.py"))
    document = graph.compile(ed, apply=True, revision=ed.graph_compile()["revision"])["document"]
    if export:
        Path(str(SCENE)+".graph.json").write_text(json.dumps(document, ensure_ascii=False, indent=2)+"\n")
    dz, dx = LAYOUTS[layout]
    for i, side in ((63, 1), (66, -1), (69, 1)):
        if (dz or dx) and (layout != "barrier" or i == 63):
            ids = list(range(i, i+3))
            for obj in ids:
                ed.scene_set(id=obj, line="object", key="locked", values=[0])
            ed.scene_move(ids=ids, by=[side*dx, 0., side*dz])
    seed = 700 if layout == "barrier" else 700+list(LAYOUTS).index(layout)
    ed.scene_set(id=82, line="lidar", key="seed", values=[seed])
    for node in document["nodes"]:
        if node["type"] == "code":
            ed.graph_edit(action="code_enable", id=node["id"], on=True)
    previous = None
    travel = drift = 0.
    hits = set()
    detours = 0
    low = 1.
    for sec in range(1, seconds+1):
        for _ in range(4):
            state = ed.sim_step(frames=15)
            positions = {s["id"]: s["position"] for s in state["shapes"]}
            low = min(low, positions[73][1])
            axle = [(positions[74][i]+positions[75][i])/2 for i in (0, 2)]
            if previous:
                travel += math.dist(axle, previous)
            previous = axle
            for contact in state.get("contacts", []):
                pair = {contact["a"], contact["b"]}
                if pair & {73, 74, 75}:
                    hits.update(pair - {0, 1, 73, 74, 75})
        nodes = {n["id"]: n for n in ed.graph_get()["nodes"]}
        for i, n in nodes.items():
            if n.get("error"):
                raise ValueError((i, n["error"]))
        route = nodes[26].get("values", {})
        detours += int(route.get("detour", 0))
        stick = nodes[17].get("values", {})
        odom = nodes[25].get("values", {})
        if odom:
            drift = max(drift, math.dist(axle, [odom["x_m"], odom["z_m"]]))
        if sec == 3:
            print("network", list(nodes[17].get("network", {})), flush=True)
        if sec < 5 or sec % 10 == 0:
            print(layout, sec, "axle", *map(lambda v: round(v, 2), axle), route, stick, hits, flush=True)
        if route.get("lap", 0) >= laps or low < .5:
            break
    ed.sim_stop()
    return dict(layout=layout, seconds=sec, lap=route.get("lap", 0), waypoint=route.get("waypoint"),
                travel_m=travel, max_drift_m=drift, min_body_y=low, sampled_contacts=sorted(hits),
                detour_samples=detours, seed=seed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=135)
    parser.add_argument("--laps", type=int, default=1)
    parser.add_argument("--layouts", choices=LAYOUTS, nargs="+", default=list(LAYOUTS))
    parser.add_argument("--export", action="store_true")
    args = parser.parse_args()
    if args.seconds < 1 or args.laps < 1:
        parser.error("seconds and laps must be positive")
    with tempfile.TemporaryDirectory(prefix="ke-lidar-") as tmp:
        env = dict(XDG_CONFIG_HOME=tmp, XDG_DATA_HOME=tmp, KE_JOURNAL=tmp+"/api.jsonl",
                   OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
        with patch.dict(os.environ, env), hidden(plugins=tmp) as ed:
            try:
                for index, layout in enumerate(args.layouts):
                    result = run(ed, layout, args.seconds, args.export and index == 0, args.laps)
                    print(json.dumps(result), flush=True)
            finally:
                ed.close()


if __name__ == "__main__":
    main()
