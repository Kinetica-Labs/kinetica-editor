"""Compare the two-wheel driver's weights in an isolated editor using physics ground truth."""
import argparse
import json
import math
from pathlib import Path
import tempfile

from ke_editor import hidden


ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "examples/scenes/two_wheels_brain.kscene"


def trial(ed, mode, seconds):
    ed.graph_edit(action="network", id=17, weight_mode=mode, all_links=True)
    ed.sim_step(frames=0)
    rows = []
    start = ed.sim_state(ids=[2])["shapes"][0]["position"]
    for _ in range(seconds):
        ed.sim_step(frames=60, state=False)
        state = ed.sim_state(ids=[2])
        position = state["shapes"][0]["position"]
        nodes = {node["id"]: node for node in ed.graph_get()["nodes"]}
        errors = [n["error"] for n in nodes.values() if n.get("error")]
        if errors:
            raise RuntimeError(errors)
        brain = nodes[17]
        # The simulated GNSS receiver needs time to acquire its first fix.
        if "network" not in brain:
            if state["time"] < 4:
                continue
            raise RuntimeError([(i, n.get("enabled"), list(n.get("values", {}))) for i,n in nodes.items()])
        frame = brain["network"]
        if brain["weight_mode"] != mode or len(frame["weights"]) != 3:
            raise RuntimeError("Missing weight data")
        goal = nodes[16]["values"]["position"]
        rows.append(dict(t=state["time"], position=position, goal=goal,
                         distance_m=math.hypot(position[0]-goal[0], position[2]-goal[2]),
                         raw=frame["layers"][-1], command=brain["values"], wheels=nodes[4]["values"]))
    ed.sim_stop()
    if not rows:
        raise RuntimeError("No samples after sensor startup")
    return dict(mode=mode, weight_id=frame["weight_id"], start=start, samples=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error("--seconds must be positive")
    trials = []
    with tempfile.TemporaryDirectory() as home, hidden(
            plugins=str(ROOT/"plugins"), ready=("virtual_stick",), env={"XDG_CONFIG_HOME": home}) as ed:
        ed.scene_open(file=str(SCENE))
        for node in ed.graph_get()["nodes"]:
            if node["type"] == "code":
                if Path(node["path"]).resolve().parent != Path(str(SCENE)+".graph"):
                    raise RuntimeError("Unexpected script location")
                ed.graph_edit(action="code_enable", id=node["id"], on=True)
        for mode in ("zero", "random", "trained"):
            run = trial(ed, mode, args.seconds)
            trials.append(run)
            samples = run["samples"]
            print(mode, run["weight_id"][:8], "min / final distance (m)",
                  round(min(s["distance_m"] for s in samples), 4), round(samples[-1]["distance_m"], 4),
                  flush=True)
    if args.report:
        args.report.write_text(json.dumps(trials, indent=2)+"\n")
    if len({tuple(t["start"]) for t in trials}) != 1 or len({t["weight_id"] for t in trials}) != 3:
        raise RuntimeError("Unmatched starts or identical weight sets")
    if any(any(row["raw"]) or any(row["command"].values()) for row in trials[0]["samples"]):
        raise RuntimeError("Nonzero commands in zero mode")


if __name__ == "__main__":
    main()
