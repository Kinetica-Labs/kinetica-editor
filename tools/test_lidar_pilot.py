"""Check exported steering, typed cube placement and the separation from simulator truth."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
from kinetica import Scene
from kinetica.node_worker import Program

FILE = ROOT / "examples/scenes/depz/depz_lidar_pilot.kscene"
SCRIPTS = Path(str(FILE) + ".graph")
LIBRARY = ROOT / "build" / ("kinetica_c.dll" if os.name == "nt" else
                           "libkinetica_c.dylib" if sys.platform == "darwin" else "libkinetica_c.so")
HAS_NUMPY = importlib.util.find_spec("numpy") is not None


def pilot(mode="trained"):
    file = SCRIPTS / "pilot.py"
    return Program(dict(path=str(file), source=file.read_text(), weight_mode=mode))


def command(program, i, bearing=0., near=None, frozen=None):
    ns = i*16_666_667
    ranges = [4.]*61
    if near:
        ranges[near:near+12] = [.58]*12
    stamp = i//11*11*16_666_667 if frozen is None else frozen
    scan = dict(ranges=ranges, sample_ns=stamp, fov_h_deg=180, rays_h=61)
    return program.evaluate(dict(ns=ns, inputs=[scan, bearing, .5, .3, 0.]))


class PositionOutput(unittest.TestCase):
    def test_position_validation(self):
        for expression in ("(1., 2., 3.)", "(1., 2.)", "(1., True, 3.)", "(1., 2., 1e999)", "5"):
            source = f"def compute() -> Position: return {expression}"
            program = Program(dict(path="position.py", source=source))
            if expression == "(1., 2., 3.)":
                self.assertEqual(program.evaluate(dict(inputs=[])), {"value": [1., 2., 3.]})
            else:
                with self.assertRaises(ValueError):
                    program.evaluate(dict(inputs=[]))

    def test_marker_has_no_control_output(self):
        doc = json.loads(Path(str(FILE)+".graph.json").read_text())
        nodes = {n["id"]: n for n in doc["nodes"]}
        self.assertFalse(any(n["type"] in ("stereo", "gnss") for n in nodes.values()))
        self.assertFalse(any(w["from"] in (16, 18) for w in doc["wires"]))
        self.assertEqual([(w["from"], nodes[w["from"]]["outputs"][w["out"]])
                          for w in doc["wires"] if w["to"] == 16], [(26, "marker")])
        self.assertEqual({w["from"] for w in doc["wires"] if w["to"] == 7 and w["in"] < 2}, {17})


@unittest.skipUnless(HAS_NUMPY, "NumPy required")
class PilotTests(unittest.TestCase):
    def test_sensor_and_goal_both_matter(self):
        p = pilot()
        for i in range(100):
            frame = command(p, i)
        self.assertGreater(frame["values"][0], .3)
        self.assertEqual([len(rows[0]) for _, rows in frame["network"]["stages"]], [61, 31, 16, 12])
        self.assertEqual([len(row) for row in frame["network"]["layers"]], [16, 24, 16, 2])
        self.assertLess(command(p, 100, -.4)["values"][1], -.65)
        self.assertGreater(command(p, 101, .4)["values"][1], .65)
        for step, near, direction in ((102, 15, -1), (169, 34, 1)):
            for i in range(step, step+67):
                out = command(p, i, near=near)
            self.assertGreater(direction*out["values"][1], .4)
            self.assertLess(out["values"][0], .1)

    def test_zero_weights_and_scan_timeout(self):
        for mode in ("zero", "trained"):
            p = pilot(mode)
            for i in range(101):
                out = command(p, i)
            if mode == "zero":
                self.assertEqual(out["values"], [0., 0.])
            for i in range(101, 132):
                out = command(p, i, frozen=99*16_666_667)
            self.assertEqual(out["values"], [0., 0.])
            self.assertIsNone(out["network"])
            if mode == "trained":
                self.assertGreater(command(p, 132)["values"][0], .2)

    @unittest.skipUnless(importlib.util.find_spec("torch"), "PyTorch required for training parity")
    def test_export_parity(self):
        import numpy as np
        import torch
        from train_lidar_pilot import Pilot
        program = pilot()
        model = Pilot()
        model.load_state_dict({k: torch.from_numpy(a) for k, a in program.env["params"].items()})
        for i in range(130):
            out = command(program, i, .25, near=15 if i > 100 else 0)
            if i == 0:
                scans = []
            elif i == 1 or not i % 11:
                scans.append(program.env["memory"].stages[0][1])
        with torch.no_grad():
            predicted = model(torch.tensor([scans[-5:]]), torch.tensor([[[.25, .5, .3, 0.]]*5]))
        np.testing.assert_allclose(out["values"], predicted[0, -1].numpy(), atol=1e-6)

    @unittest.skipUnless(LIBRARY.is_file(), "Requires built native SDK")
    def test_position_routed_to_cube_on_next_step(self):
        with Scene.native(LIBRARY, ROOT/"data") as scene:
            scene.open(str(FILE))
            scene.load_graph(str(FILE), trust_code=True)
            scene.step(250)
            before = {n["id"]: n.get("values") for n in scene.ed.graph_get()["nodes"]}
            scene.step(1)
            after = {n["id"]: n.get("values") for n in scene.ed.graph_get()["nodes"]}
            self.assertEqual(before[26]["marker"], after[16]["position"])
            self.assertGreater(before[17]["throttle"], .05)
            self.assertNotEqual(before[16]["position"], after[16]["position"])


if __name__ == "__main__":
    unittest.main()
