"""Measure a stereo pilot in an isolated editor. Physics samples never enter the policy."""
import argparse
import csv
import math
import socket
import tempfile
import time
from pathlib import Path

from ke_editor import hidden

SCENE = Path(__file__).resolve().parents[1]/"examples/scenes/two_wheels_stereo_cnn.kscene"


def measure(ed, seconds, file, scene, offset, yaw):
    ed.scene_open(file=str(scene.resolve()))
    if offset:
        ed.scene_move(ids=[2, 3, 4], by=[0., 0., offset])
    if yaw is not None:
        ed.scene_set(id=2, line="shape", key="rotation", values=[0., yaw, 0.])
    for i in (22, 17, 4):
        ed.graph_edit(action="code_enable", id=i, on=True)
    ed.sim_play()
    initial = ed.sim_state()
    walls = [(s["id"], s["position"][0], s["position"][2]) for s in initial["shapes"]
             if s["name"].startswith("Стена ")]
    if not walls:
        raise RuntimeError("Missing circuit walls")
    log = csv.writer(file)
    log.writerow(["time", "x", "y", "z", "path_m", "wall_N", "throttle", "turn"])
    previous = None
    distance = last = contacts = commanded = 0
    deadline = time.monotonic() + 3 * seconds + 15
    while time.monotonic() < deadline:
        state = ed.sim_state(ids=[2])
        t = state["time"]
        x, y, z = state["shapes"][0]["position"]
        if previous is not None:
            distance += math.dist(previous, (x, z))
        previous = x, z
        near = [i for i, a, b in walls if math.hypot(a-x, b-z) < 1.]
        force = sum(c["value"] for c in ed.sim_measure(objects=near)["channels"]
                    if c["id"].endswith("/contact force")) if near else 0.
        contacts += int(force > 0.)
        nodes = {n["id"]: n for n in ed.graph_get()["nodes"]}
        errors = [n["error"] for n in nodes.values() if n.get("error")]
        if errors:
            raise RuntimeError(errors)
        command = nodes[17].get("values", {})
        throttle, turn = command.get("throttle", 0.), command.get("turn", 0.)
        commanded += int(throttle > 0)
        log.writerow([t, x, y, z, distance, force, throttle, turn])
        if t >= last or t >= seconds:
            file.flush()
            print(f"t={t:.2f}   position {x:.2f} {y:.2f} {z:.2f}   path {distance:.2f} m   "
                  f"contact samples {contacts}   stick {throttle:+.2f} {turn:+.2f}", flush=True)
            last = t + 5.
        if t > 5. and commanded == 0:
            raise RuntimeError("No drive command in five seconds")
        if y < .5:
            raise RuntimeError("Robot fell")
        if t >= seconds:
            ed.sim_stop()
            return
        time.sleep(.10)
    raise TimeoutError("Simulation stalled")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--seconds", type=float, default=130.)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--offset", type=float, default=0., help="Start offset along Z in metres")
    parser.add_argument("--yaw", type=float, help="Override initial Y rotation in degrees")
    parser.add_argument("--drop", type=float, default=0., help="Erase this fraction of 8x8 depth tiles on average")
    args = parser.parse_args()
    if not 0 <= args.drop < 1 or args.seconds <= 0:
        parser.error("Expected 0 <= drop < 1 and positive duration")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    with (tempfile.TemporaryDirectory(prefix="ke-cnn-test-") as tmp, args.log.open("w") as output,
          hidden(port=port, plugins=tmp, env={"KE_EDITOR_PORT": str(port), "XDG_CONFIG_HOME": tmp,
                                             "KE_STEREO_CNN_DROP": str(args.drop),
                                             "OPENBLAS_NUM_THREADS": "1"}) as client):
        measure(client, args.seconds, output, args.scene, args.offset, args.yaw)
