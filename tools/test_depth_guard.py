"""Exercise the depth robot contract, persisted wiring and closed balance loop."""
import importlib.util
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
from kinetica import OperationError, Scene  # noqa: E402
from kinetica.core import find_core  # noqa: E402

SCENE = ROOT / "examples/scenes/depz/depz_depth_guard.kscene"
GRAPH = Path(str(SCENE) + ".graph")
gate = runpy.run_path(str(GRAPH / "guard.py"))["compute"]


class DepthGuard(unittest.TestCase):
    def test_thresholds_and_nonfinite_inputs(self):
        self.assertEqual(gate(1, -2, 300, 35, 900)[:2], (.9375, -1))
        self.assertEqual(gate(.8, .6, 0, 100, 675)[:2], (.4, .6))
        for data, reason in [((-1, 80, 1200), "no_frame"), ((301, 80, 1200), "stale"),
                             ((1, 34, 1200), "poor_depth"), ((1, 90, -1), "poor_depth"),
                             ((1, 90, 450), "blocked")]:
            result = gate(.8, .6, *data)
            self.assertEqual(result[:2], (0, 0))
            self.assertEqual(getattr(result, reason), 1)
            self.assertEqual(sum(result[2:]), 1)
        for invalid in (float("nan"), float("inf"), -float("inf")):
            for index in range(5):
                args = [.8, .6, 1, 90, 1200]
                args[index] = invalid
                self.assertEqual(gate(*args)[:2], (0, 0))

    @unittest.skipUnless(os.environ.get("KE_LAKE_EXECUTABLE"), "Optional Lean parity check")
    def test_lean_boundaries(self):
        program = [os.environ["KE_LAKE_EXECUTABLE"], "env", "lean", "-DwarningAsError=true",
                   "--run", "DepthGuard.lean", "cases"]
        output = subprocess.check_output(program, cwd=ROOT / "formal", text=True)
        seen = set()
        for line in output.splitlines():
            if not line.startswith("case "):
                continue
            age, valid, ahead, allowed = map(int, line.split()[1:])
            seen.add((age, valid, ahead))
            result = gate(.8, -.6, age, valid, ahead)
            self.assertEqual(result.turn, -.6 * allowed, line)
            self.assertEqual(result.throttle > 0, bool(allowed), line)
            self.assertEqual(sum(result[2:]), 1 - allowed, line)
        self.assertEqual(len(seen), 315)


class DepthRobot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            find_core()
        except FileNotFoundError as exc:
            raise unittest.SkipTest(str(exc)) from exc

    def test_source_matches_saved_ports_and_no_world_input(self):
        graph = runpy.run_path(str(GRAPH) + ".py")["graph"]
        saved = json.loads(Path(str(GRAPH) + ".json").read_text(encoding="utf-8"))
        with Scene() as scene:
            scene.open(str(SCENE))

            def wiring(document):
                scene.editor.graph_compile(document=document, apply=True)
                return [(w["from"], w["from_port"], w["to"], w["to_port"], w["type"])
                        for w in scene.ed.graph_get()["wires"]]

            edges = wiring(saved)
            self.assertEqual(edges, wiring(graph.document()))
            self.assertEqual([(a, p) for a, p, b, _, _ in edges if b == 17], [(24, "camera")])
            self.assertFalse(any(a == 18 for a, *_ in edges))
            self.assertEqual({a for a, _, b, _, _ in edges if b == 25}, {17})
            self.assertEqual({a for a, _, b, _, _ in edges if b == 4}, {1, 22, 25})
            for wire in saved["wires"]:
                if wire["from"] == 25 and wire["to"] == 4:
                    wire["in"] = 1 - wire["in"]
            with self.assertRaisesRegex(OperationError, "throttle.*turn"):
                scene.editor.graph_compile(document=saved, apply=True)

    @unittest.skipUnless(importlib.util.find_spec("cv2") and importlib.util.find_spec("numpy"),
                         "OpenCV and NumPy")
    def test_blind_then_recover(self):
        import numpy as np

        with Scene() as scene:
            scene.open(str(SCENE))
            frame = None
            scene.load_graph(SCENE, trust_code=True, stereo=lambda sensor, ns: frame)

            def step(disparity, frames):
                nonlocal frame
                frame = None if disparity is None else (np.full((256, 512), disparity, np.int16), 124., .1)
                scene.ed.sim_step(frames=frames, state=False)
                pose = scene.ed.sim_state(ids=[2])["shapes"][0]["position"]
                self.assertGreater(pose[1], .60)
                nodes = {n["id"]: n["values"] for n in scene.ed.graph_get()["nodes"]}
                return nodes[25], nodes[4]

            self.assertGreater(step(64, 113)[0]["throttle"], 0)
            for disparity, frames, reason in ((None, 70, "no_frame"), (0, 8, "poor_depth"), (480, 4, "blocked")):
                cmd, motors = step(disparity, frames)
                self.assertEqual(cmd[reason], 1)
                self.assertEqual((cmd["throttle"], cmd["turn"]), (0, 0))
                self.assertGreater(max(abs(v) for v in motors.values()), .001)
            self.assertGreater(step(64, 35)[0]["throttle"], 0)


if __name__ == "__main__":
    unittest.main()
