"""Test observed-space navigation and learned passage ranking without the editor."""
from graphlib import TopologicalSorter
from importlib.util import find_spec
import json
from pathlib import Path
import runpy
import unittest

from eval_slalom_frontier import MODEL, ROOT, SCENE, mirror_scene
from graph_algebra import Graph


def finish(search):
    for _ in range(200):
        try:
            next(search)
        except StopIteration as result:
            return result.value
    raise AssertionError("Search did not terminate")


class FrontierTests(unittest.TestCase):
    def setUp(self):
        self.module = runpy.run_path(str(MODEL.parent / "frontier.py"))
        self.pilot = self.module["Explorer"]()

    def test_graph_ports_and_no_hidden_scene_input(self):
        doc = json.loads(SCENE.with_suffix(".kscene.graph.json").read_text(encoding="utf8"))
        graph = Graph.read(doc)
        nodes = {n["id"]: n for n in doc["nodes"]}
        signature = runpy.run_path(str(ROOT / "clients/python/kinetica/node_worker.py"))["signature"]
        for node in nodes.values():
            if node["type"] == "code":
                spec = signature((MODEL.parent / node["file"]).read_text(encoding="utf8"))
                self.assertEqual(node["inputs"], spec["names"])
                for field in ("outputs", "channels", "returns"):
                    self.assertEqual(node[field], spec[field])
        order = TopologicalSorter()
        inputs = {}
        for a, out, b, port in graph.edges:
            order.add(b, a)
            inputs[b, nodes[b]["inputs"][port]] = (a, nodes[a]["outputs"][out])
        list(order.static_order())
        self.assertEqual({key: value for (n, key), value in inputs.items() if n == 27}, {
            "pos_x": (26, "pos_x"), "pos_z": (26, "pos_z"), "goal": (16, "position"),
            "scan": (24, "obstacles"), "attitude": (1, "bodyOrientation"),
            "yaw_bias": (26, "yaw_bias")})
        self.assertEqual(inputs[4, "throttle"], (17, "throttle"))
        self.assertEqual(inputs[4, "turn"], (17, "turn"))
        self.assertEqual(inputs[17, "error"], (27, "error"))

    def test_returns_do_not_reveal_hidden_space(self):
        memory = self.pilot.memory
        memory.observe((0, 0), {(20, 0), (80, 80)})
        self.assertIn((16, 0), memory.visible_free)
        self.assertNotIn((20, 0), memory.visible_free)
        self.assertNotIn((21, 0), memory.visible_free)
        self.assertNotIn((40, 40), memory.visible_free)
        memory.observe((0, 0), set())
        self.assertFalse(memory.visible_free)
        self.pilot.safe = {(0, 0), (1, 0), (3, 0)}
        self.assertFalse(self.pilot.can_drive((0, 0), (3, 0)))
        self.assertFalse(finish(self.pilot.route((0, 0), (3, 0))))

    def test_goal_known_exits_exploration_and_stale_scan_stops(self):
        step = self.module["compute"]
        args = (0., 0., (1., 0., 0.), {"sample_ns": 1, "ranges": [3.]*360},
                (1., 0., 0., 0.), 0.)
        result = step(*args, dt=1/60)
        self.assertTrue(result.valid)
        self.assertEqual(result.choices, 0)
        for _ in range(36):
            result = step(*args, dt=1/60)
        self.assertEqual(result, self.module["STOP"])

    def test_geometric_mode_bypasses_inference(self):
        self.pilot.safe = {(x, z) for x in range(-8, 9) for z in range(-8, 9)}
        route = self.pilot.rank((0, 0), (85, 0))
        self.assertGreater(len(route), 1)
        self.assertEqual(list(map(len,route[0][2])), [16, 24, 12, 3])
        self.pilot.geometric = True
        def fail(*_):
            raise AssertionError("Geometric control ran a network")
        self.module["PASSAGES"]["predict"] = fail
        control = self.pilot.rank((0, 0), (85, 0))
        self.assertEqual({p[1] for p in route}, {p[1] for p in control})
        self.assertTrue(all(p[2] is None for p in control))

    def test_mirror_only_changes_hidden_wall_and_trim(self):
        text = SCENE.read_text(encoding="utf8")
        mirror = mirror_scene(text)
        self.assertEqual(mirror.replace(" -1.71 rotation", " 1.71 rotation"), text)
        self.assertEqual(mirror.count(" -1.71 rotation"), 2)

    @unittest.skipUnless(find_spec("torch"), "PyTorch is optional outside training")
    def test_inference_matches_torch(self):
        import torch
        generator = torch.Generator().manual_seed(528)
        x = torch.rand(512, 16, generator=generator)
        x[:, 1] = 2*x[:, 1]-1
        y = x
        for w,b in self.module["WEIGHTS"]:
            y = torch.nn.functional.linear(y, torch.tensor(w), torch.tensor(b))
            if y.shape[1] != 3:
                y = y.tanh()
        y[:, 0] = y[:, 0].sigmoid()
        y[:, 1:] = y[:, 1:].relu()
        predict = self.module["PASSAGES"]["predict"]
        pred = torch.tensor([predict(row, self.module["WEIGHTS"])[-1] for row in x.tolist()])
        self.assertLess((pred-y).abs().max().item(), 1e-6)
