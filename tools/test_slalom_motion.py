"""Check temporal isolation, sensor-only inference, graph wiring and matched noise trials."""
from importlib.util import find_spec
import json
import math
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import unittest

import collect_slalom_motion as data
import slalom_motion_scene as scene


class MotionTests(unittest.TestCase):
    def test_interactive_stick(self):
        graph = scene.forecast_graph(interactive=True)
        nodes = {n["id"]: n for n in graph["nodes"]}
        self.assertFalse(any(n["type"] == "gamepad" for n in nodes.values()))
        self.assertNotEqual(nodes[18]["x"], nodes[28]["x"])
        self.assertEqual(nodes[28]["inputs"], ["demand", "heading"])
        self.assertEqual(nodes[28]["outputs"], ["linear_mps", "yaw_rate"])
        self.assertEqual([(w["out"], w["to"], w["in"]) for w in graph["wires"] if w["from"] == 17],
                         [(0,28,0), (1,28,1)])
        self.assertEqual({w["to"] for w in graph["wires"] if w["from"] == 28}, {4,27})
        self.assertFalse(any(w["from"] == 27 for w in graph["wires"]))
        worker = runpy.run_path(str(scene.WORKER))
        sizes = worker["signature"](scene.STICK.read_text())["layers"]
        self.assertEqual(sizes, [2, 24, 16, 2])
        compute = runpy.run_path(str(scene.STICK))["compute"]
        for demand, angle in [(0.,0.), (1.,.1), (-1.,-.2), (1.,-2.)]:
            drive, turn = compute(demand, angle)
            frame = worker["network_frame"](sizes, compute.__globals__["kinetica_frame"])
            self.assertEqual([len(v) for v in frame["layers"]], sizes)
            self.assertEqual(frame["layers"][0], [demand, max(-1., angle/1.6)])
            self.assertEqual(len(frame["outputs"]), 2)
            self.assertAlmostEqual(drive, 0. if demand == 0. or abs(angle) > 1.5
                                   else .96*frame["layers"][-1][0])
            self.assertEqual(turn == 0, angle == 0)
            self.assertGreaterEqual(turn * angle, 0)

    def test_network_frame_contract(self):
        worker = runpy.run_path(str(scene.WORKER))
        for widths in ("(1,)", "(1,129)", "(2,False)", "(2,get_size())"):
            with self.assertRaises(ValueError):
                worker["signature"](f"KINETICA_LAYERS = {widths}\ndef compute(x: float) -> float: return x")
        for layers in ([], [[1], [2, 3]], [[True], [1]], [[0], [math.nan]], [[math.inf], [1]]):
            self.assertIsNone(worker["network_frame"]([1,1], dict(layers=layers)))

    def test_matched_noise(self):
        groups = [set(c["seed"] for c in data.split(name))
                  for name in ("fit", "calibrate", "test", "noise")]
        self.assertEqual([len(g) for g in groups], [64, 16, 32, 16])
        self.assertEqual(len(set.union(*groups)), sum(map(len, groups)))
        for seed in groups[-1]:
            trials = [c for c in data.split("noise") if c["seed"] == seed]
            self.assertEqual(tuple(c["cm"] for c in trials), data.LEVELS)
            self.assertEqual(len({json.dumps(dict(c, cm=0)) for c in trials}), 1)

    def test_observer_only(self):
        with TemporaryDirectory() as tmp:
            path = scene.make_scene(Path(tmp))
            graph = json.loads(path.with_suffix(".kscene.graph.json").read_bytes())
            original = json.loads(scene.BASE.with_suffix(".kscene.graph.json").read_bytes())
            self.assertEqual([w for w in graph["wires"] if w["to"] != 27], original["wires"])
            self.assertFalse(any(w["from"] in (27,18) and w["to"] == 27 for w in graph["wires"]))
            self.assertTrue((path.with_suffix(".kscene.graph")/"forecast.json").is_file())
            with self.assertRaises(FileExistsError):
                scene.make_scene(Path(tmp))

    @unittest.skipUnless(find_spec("torch") and find_spec("numpy"), "Training dependencies")
    def test_online_matches_offline_and_uses_no_future(self):
        import numpy as np
        import train_slalom_motion as train
        node = runpy.run_path(str(scene.SCRIPTS/"forecast.py"))
        obs = np.random.default_rng(711).normal(0, .04, (61,16))
        angles = 3.11+np.arange(61)*.005
        obs[:,0] = np.cos(angles/2)
        obs[:,1] = obs[:,3] = 0
        obs[:,2] = -np.sin(angles/2)
        obs[:,4] = 1.
        for i, row in enumerate(obs[:31]):
            args = (tuple(row[:4]), (row[4], 1., row[5]), *row[8:])
            result = node["compute"](*args, dt=1/60)
            self.assertEqual(result.ready, float(i == 30))
        features, goal, *_ = train.observations(obs, np.array([30]))
        obs[31:] = 1.e6
        later, later_goal, *_ = train.observations(obs, np.array([30]))
        np.testing.assert_array_equal(features, later)
        np.testing.assert_array_equal(goal, later_goal)
        expected = node["predict"]([*features.ravel(), *goal.ravel()], node["load"]())
        np.testing.assert_allclose(result, expected, atol=1.e-8)
        self.assertEqual(node["compute"](*args, dt=0.), node["EMPTY"])
        self.assertEqual(node["compute"](*args, dt=1/60), node["EMPTY"])
        ref = np.zeros((61,3))
        ref[30,2] = math.pi-.05
        ref[60] = [-1., 0., -math.pi+.05]
        np.testing.assert_allclose(train.labels(ref,np.array([30])),
                                   [[math.cos(.05), math.sin(.05), .10]], atol=1.e-10)
