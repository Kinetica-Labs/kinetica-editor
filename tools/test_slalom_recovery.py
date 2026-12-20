"""Verify randomization, course scoring, decoder continuity and training isolation."""
from importlib.util import find_spec
import json
from math import atan2, cos, hypot, pi, radians, sin
import re
import runpy
import unittest

from graph_algebra import Graph
import train_slalom_recovery as training

node = runpy.run_path(str(training.FOLDER/"student.py"))


class VariationTests(unittest.TestCase):
    def test_mounts_gate_edges_and_noise(self):
        for seed in (*training.TRAIN, *training.VALID, *training.TEST):
            scene, p = training.scene(seed), training.condition(seed)
            self.assertEqual(scene.count(f"noise 1 seed {seed}\n"), 3)
            self.assertIn(f'latency_ms {p["latency_ms"]} ', scene)
            self.assertIn(f'accuracy_pct {p["lidar_pct"]} ', scene)
            self.assertIn(f'h_acc_m {p["cm"]/100:g} ', scene)
            self.assertIn(f'rigid density {65*p["body"]:.5f} ', scene)
            self.assertEqual(scene.count(f'rigid density {38*p["wheel"]:.5f} friction {p["friction"]} '), 2)
            shapes = {int(i): data.split() for i, data in re.findall(
                r"  object id (\d+) .*\n(?:  tags .*\n)?  (shape .*)", scene)}
            for i, offset in [(2, 0), (3, -.25), (4, .25)]:
                shape = shapes[i]
                a = radians(p["yaw_deg"])
                self.assertAlmostEqual(float(shape[7]), p["x"]+offset*sin(a), places=6)
                self.assertAlmostEqual(float(shape[9]), p["z"]+offset*cos(a), places=6)
                self.assertEqual(float(shape[12]), p["yaw_deg"])
            for j, gap in enumerate(p["gaps"]):
                i = 63+j*3
                length, z = float(shapes[i][5]), float(shapes[i][9])
                self.assertAlmostEqual(abs(z)+length/2, 2.27)
                self.assertAlmostEqual(4.54-length, gap)
                self.assertEqual(z < 0, p["pattern"][j] == "+")
                for field in (5, 7, 9):  # Trim follows width, x and z.
                    self.assertEqual(shapes[i][field], shapes[i+1][field])
                self.assertAlmostEqual(abs(float(shapes[i+2][9]))+.06, 2.27-gap)

    def test_splits_and_selection(self):
        self.assertTrue(set(training.TRAIN).isdisjoint((*training.VALID, *training.TEST)))
        self.assertTrue(set(training.TEST).isdisjoint(training.VALID))
        for s in (*training.TEST, *training.VALID):
            with self.assertRaises(ValueError):
                training.drive((s, "teacher", True))
            with self.assertRaises(ValueError):
                training.labels((s, "demo"))
        with self.assertRaises(ValueError):
            training.rank([{"seed": s} for s in training.TEST])
        finishes = [dict(seed=s, status="finish", gates=3, time_s=45.) for s in training.VALID]
        with_crash = [dict(finishes[0], status="collision", time_s=1.), *finishes[1:]]
        self.assertLess(training.rank(finishes), training.rank(with_crash))


class DecisionTests(unittest.TestCase):
    def test_does_not_steer_between_two_different_peaks(self):
        scores = [-1.]*36
        scores[5] = scores[-5] = 1.
        for side in (-1, 1):
            turn = node["decode_angle"](scores, 0., 0., side*.7)
            self.assertAlmostEqual(turn*180, 50*side)
        self.assertAlmostEqual(180*node["decode_angle"]([1.]+[0.]*35, radians(179), radians(-179), None), -2.)

    def test_symmetric_turn_has_linear_center_and_matched_slope(self):
        f = node["steer"]
        join = .425/2.8
        for x in (0., .05, join, .32, .8, pi):
            self.assertAlmostEqual(f(x, True), -f(-x, True))
            self.assertLessEqual(abs(f(x, True)), .85)
            if x <= join:
                self.assertAlmostEqual(f(x, True), 2.8*x)
        self.assertAlmostEqual((f(join+1e-6, True)-f(join-1e-6, True))/2e-6, 2.8)
        self.assertLess(f(.32, True), f(.32, False))

    def test_ring_invariant_to_world_yaw(self):
        hits = [(.14, .56), (1.05, .2), (-1.1, .39), (4., .5)]
        a = 1.76
        shifted = [(k+a*6/pi, near) for k, near in hits]
        self.assertEqual(node["ring_of"](hits, .57), node["ring_of"](shifted, .57+a))

    def test_deployed_graph_and_reset(self):
        doc = json.loads(training.SCENE.with_suffix(".kscene.graph.json").read_bytes())
        original = json.loads(training.mem.SCENE.with_suffix(".kscene.graph.json").read_bytes())
        self.assertEqual(Graph.read(doc).edges, Graph.read(original).edges)
        worker = runpy.run_path(str(training.local.d.ds.ROOT/"clients/python/kinetica/node_worker.py"))
        for n in doc["nodes"]:
            if n["type"] != "code":
                continue
            spec = worker["signature"]((training.FOLDER/n["file"]).read_text(encoding="utf-8"))
            self.assertEqual(spec["names"], n["inputs"])
            for field in ("outputs", "channels", "returns"):
                self.assertEqual(spec[field], n[field])
        scan = {"sample_ns": 1, "ranges": [-1.]*360}
        args = (0., 0., (6., 0., 0.), scan, (1., 0., 0., 0.), 0.)
        compute = node["compute"]
        self.assertEqual(compute(*args, dt=0.), (0., 0., 0.))
        state = compute(*args, dt=1/60)
        self.assertLessEqual(abs(state.angle_norm), 1.)
        for _ in range(36):
            state = compute(*args, dt=1/60)
        self.assertEqual(state, (0., 0., 0.))


@unittest.skipUnless(all(find_spec(module) for module in ("torch", "scipy", "skimage")),
                     "Optional training packages missing")
class TrainingTests(unittest.TestCase):
    def test_teacher_avoids_wall_and_preserves_both_passages(self):
        import numpy as np
        vectors = np.array(node["VECTORS"])
        wall = [(atan2(z, 1.2)*6/pi, 1.-hypot(1.2, z)/4) for z in np.arange(-.5, .501, .02)]
        target = training.target_values(wall, 0., 6., vectors)
        self.assertGreater(min(target[6], target[-6]), target[0]+1.)
        self.assertAlmostEqual(target[6], target[-6], places=5)

    def test_same_scores_as_pytorch(self):
        import torch
        net = json.loads((training.FOLDER/"network.json").read_bytes())
        _, layers = node["check_network"](net)
        ring = [i/40. for i in range(36)]
        data = torch.tensor([ring+[.7]])
        x = training.inputs(data)[0]
        inputs = node["candidates"](ring, 2.8)
        torch.testing.assert_close(x, torch.tensor(inputs), atol=1e-6, rtol=0)
        for i, (w, b) in enumerate(layers):
            x = torch.nn.functional.linear(x, torch.tensor(w), torch.tensor(b))
            if i < len(layers)-1:
                x = torch.tanh(x)
        py = torch.tensor([node["score"](v, layers) for v in inputs])
        torch.testing.assert_close(x[:, 0], py, atol=1e-5, rtol=0)
