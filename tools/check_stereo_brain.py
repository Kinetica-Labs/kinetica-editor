"""Compare saved stereo policies in a private editor, recording closed-loop observations."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import socket
import tempfile
import time

from ke_editor import EDITOR_DIR, hidden


SCENE = Path(EDITOR_DIR) / "examples/scenes/depz/depz_stereo_brain.kscene"
MODEL = Path(str(SCENE) + ".graph") / "model.npz"
# Transverse displacement in metres, rotation in degrees, width in metres.
CASES = {
    "learn_left": (-.22, 41., .76),
    "learn_right": (.23, 58., .80),
    "learn_wide": (.02, 49., .88),
    "test_center": (0., 50., .72),
    "test_left": (-.19, 55., .79),
    "test_right": (.19, 44., .76),
    "test_wide": (-.04, 53., .84),
}


def copy_scene(root, model):
    scene = root / "examples/scenes/depz" / SCENE.name
    scene.parent.mkdir(parents=True)
    for suffix in ("", ".graph.json"):
        shutil.copyfile(str(SCENE) + suffix, str(scene) + suffix)
    scripts = Path(str(scene) + ".graph")
    shutil.copytree(MODEL.parent, scripts, ignore=shutil.ignore_patterns("__pycache__", "*.npz"))
    shutil.copyfile(model, scripts / MODEL.name)
    for name in ("depz_balance_memory.kscene.graph", "depz_balance_stereo.kscene.graph"):
        folder = scene.parent / name
        folder.mkdir()
        for script in ("motion.py", "route.py") if "memory" in name else ("stereo.py",):
            shutil.copyfile(SCENE.parent / name / script, folder / script)
    floor = Path("models/ur5e/studio-floor.png")
    target = root / "examples" / floor
    target.parent.mkdir(parents=True)
    shutil.copyfile(SCENE.parents[2] / floor, target)
    return scene


def measure(ed, scene, case, seconds):
    offset, yaw, width = CASES[case]
    ed.scene_open(file=str(scene))
    for key, value in (("position", [2.92+.766*offset, .59, .643*offset]),
                       ("rotation", [0., yaw, 0.]), ("size", [.6, 1.18, width])):
        ed.scene_set(id=952, line="shape", key=key, values=value)
    for node in (6, 7, 25, 26, 17, 27):
        if not ed.graph_edit(action="code_enable", id=node, on=True)["enabled"]:
            raise RuntimeError(f"Cannot enable node {node}")
    ed.sim_play()
    samples = []
    status = "timeout"
    deadline = time.monotonic() + 3*seconds + 20.
    while time.monotonic() < deadline:
        nodes = {n["id"]: n for n in ed.graph_get()["nodes"]}
        errors = [n["error"] for n in nodes.values() if n.get("error")]
        if errors:
            raise RuntimeError(errors)
        pilot = nodes[17]
        now = pilot.get("sample_ns", 0)*1e-9
        layers = pilot.get("network", {}).get("layers")
        route = nodes[26].get("values", {})
        if now >= 5. and not samples:
            raise RuntimeError("No stereo network activations after five seconds")
        if not layers or not route or (samples and samples[-1]["time"] >= now):
            time.sleep(.03)
            continue
        # These measurements are for scoring only and never written to the graph.
        x, y, z = nodes[18]["values"]["position"]
        pose = nodes[25]["values"]
        forces = [c["value"] for c in ed.sim_measure(objects=[952, 63, 66, 69])["channels"]
                  if c["id"].endswith("/contact force")]
        if len(forces) != 4:
            raise RuntimeError("Missing obstacle contact channels")
        waypoint = int(route["waypoint"])
        samples.append(dict(time=now, body=[x, y, z], waypoint=waypoint, force=max(forces),
                            clearance=pose["clearance_m"], age=pose["age_s"],
                            inputs=layers[0], stick=layers[-1], drive=nodes[27]["values"]["throttle"]))
        if y < .5 or max(forces) > 0.:
            status = "fall" if y < .5 else "contact"
            break
        if waypoint >= 8 and x > 4.25 and abs(z+1.23) < .55:
            status = "pass"
            break
        if now >= seconds:
            break
        time.sleep(.075)
    else:
        raise TimeoutError("Editor failed to advance")
    ed.sim_stop()
    return dict(case=case, geometry=CASES[case], status=status, samples=samples)


def run(output, model, cases, seconds):
    output.mkdir(parents=True, exist_ok=True)
    digest = hashlib.sha256(model.read_bytes()).hexdigest()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    with tempfile.TemporaryDirectory(prefix="ke-stereo-eval-") as tmp:
        scene = copy_scene(Path(tmp), model)
        plugins = Path(tmp) / "plugins"
        plugins.mkdir()
        env = {"XDG_CONFIG_HOME": tmp, "KE_EDITOR_PORT": str(port), "OPENBLAS_NUM_THREADS": "1"}
        with hidden(port=port, plugins=str(plugins), env=env) as ed:
            for case in cases:
                result = measure(ed, scene, case, seconds)
                result["model_sha256"] = digest
                path = output / (case + ".json")
                path.write_text(json.dumps(result, allow_nan=False), encoding="utf8")
                last = result["samples"][-1]
                print(case, result["status"], round(last["time"], 2), last["waypoint"],
                      len(result["samples"]), "samples", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    parser.add_argument("--seconds", type=float, default=44.)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("Expected a positive time limit")
    run(args.output, args.model, args.cases, args.seconds)
