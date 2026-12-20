"""Check body-frame features, controller units and deployment of the local policy."""
import json
from math import cos, pi, sin
import runpy
import unittest

from graph_algebra import Graph
import train_slalom_local as train

local = runpy.run_path(str(train.STUDENT))
identity = (1., 0., 0., 0.)


class LocalPolicyTests(unittest.TestCase):
    def test_rotation_of_whole_world_preserves_features(self):
        ranges = [-1.]*360
        ranges[180], ranges[138], ranges[244] = 1., 2., 1.5

        def at(a):
            q = (cos(a/2), 0., -sin(a/2), 0.)
            return local["features"](3*cos(a)-sin(a), 3*sin(a)+cos(a),
                                     local["points"](ranges, q), a, .4, .1)
        initial = at(0.)
        self.assertEqual(len(initial), 16)
        self.assertGreater(initial[2], .6)
        for yaw in (1.2, pi, -2.1):
            for x, y in zip(at(yaw), initial):
                self.assertAlmostEqual(x, y)

    def test_reflection_and_wrap(self):
        x = [1., 2., *range(12), 3., 4.]
        y = [.2, -.7]
        a, b = train.mirror(x, y)
        self.assertEqual(a, [1., -2., 0, *range(11, 0, -1), 3., -4.])
        self.assertEqual(train.mirror(a, b), (x, y))
        obs = local["Observer"]()
        scan = {"sample_ns": 1, "ranges": [-1.]*360}
        for a in (pi-.01, -pi+.01):
            obs.step(scan, (cos(a/2), 0., -sin(a/2), 0.), .02)
        self.assertAlmostEqual(obs.rate, .2)

    def test_bounds_stale_scan_and_close_goal(self):
        net = [([[0.]*16]*2, [8., -4.])]
        v, w = local["infer"]([0.]*16, net)
        self.assertAlmostEqual(v, .4416)
        self.assertAlmostEqual(w, -1.887)
        pilot = local["Pilot"]()
        scan = {"sample_ns": 1, "ranges": [-1.]*360}
        self.assertEqual(pilot.step(0., 0., (0., 0., 0.), scan, identity, 0., .01), (0., 0.))
        for _ in range(30):
            pilot.observer.step(scan, identity, .02)
        self.assertEqual(pilot.step(0., 0., (8., 0., 0.), scan, identity, 0., .01), (0., 0.))

    def test_controllers_produce_equivalent_wheel_commands(self):
        old = runpy.run_path(str(train.ev.ROBUST.with_name("balance.py")))["compute"]
        new = runpy.run_path(str(train.STUDENT.with_name("balance.py")))["compute"]
        for throttle, turn in [(.3, .4)]*20 + [(-.22, -.6)]*20:
            state = (.03, -.1, -.8, 1.)
            expected = old(throttle, turn, *state, dt=1/60)
            actual = new(.96*throttle, 2.22*turn, *state, dt=1/60)
            for x, y in zip(expected, actual):
                self.assertAlmostEqual(x, y)

    def test_training_never_labels_held_courses(self):
        for seed in (*train.d.TEST, *train.ev.SPLITS["fresh"]):
            with self.assertRaises(ValueError):
                train.observations((seed, 2, "teacher"))

    def test_saved_graph_ports_and_weights(self):
        graph = json.loads(train.SCENE.with_suffix(".kscene.graph.json").read_bytes())
        edges = Graph.read(graph).edges
        self.assertIn((22, 4, 17, 5), edges)
        self.assertFalse(any(a == 18 for a, b in edges.values()))
        worker = runpy.run_path(str(train.d.ds.ROOT/"clients/python/kinetica/node_worker.py"))
        for node in graph["nodes"]:
            if node["type"] == "code":
                spec = worker["signature"](train.STUDENT.with_name(node["file"]).read_text(encoding="utf-8"))
                self.assertEqual(node["inputs"], spec["names"])
                for kind in ("outputs", "channels", "returns"):
                    self.assertEqual(node[kind], spec[kind])
        net = local["check_network"](json.loads(train.STUDENT.with_name("network.json").read_bytes()))
        self.assertEqual([(len(w[0]), len(b)) for w, b in net], [(16, 24), (24, 2)])
