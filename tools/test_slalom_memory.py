"""Verify causal memory, training isolation and the lidar veto on local proposals."""
from importlib.util import find_spec
import json
from math import atan2, hypot, pi
import re
import runpy
import unittest

from graph_algebra import Graph
import train_slalom_memory as train

runtime = runpy.run_path(str(train.STUDENT))


class PolicyTests(unittest.TestCase):
    def test_graph_ports_and_model(self):
        doc = json.loads(train.SCENE.with_suffix(".kscene.graph.json").read_bytes())
        original = json.loads(train.local.SCENE.with_suffix(".kscene.graph.json").read_bytes())
        self.assertEqual(Graph.read(doc).edges, Graph.read(original).edges)
        worker = runpy.run_path(str(train.local.d.ds.ROOT/"clients/python/kinetica/node_worker.py"))
        for node in doc["nodes"]:
            if node["type"] == "code":
                source = train.STUDENT.with_name(node["file"]).read_text(encoding="utf-8")
                spec = worker["signature"](source)
                self.assertEqual(node["inputs"], spec["names"])
                for name in ("outputs", "channels", "returns"):
                    self.assertEqual(node[name], spec[name])
        for name, path in train.BUNDLED.items():
            net = json.loads(path.read_bytes())
            self.assertEqual(runtime["check_network"](net)[0], train.KINDS[name])
            if name == "guard":
                saved = json.loads(train.local.STUDENT.with_name("network.json").read_bytes())
                self.assertEqual(net[1], saved)
            net[1][0][0][0].pop()
            with self.assertRaises(ValueError):
                runtime["check_network"](net)

    def test_no_training_on_held_trajectories(self):
        for seed in (*train.local.d.TEST, *train.local.ev.SPLITS["fresh"], *train.TRANSFER):
            with self.assertRaises(ValueError):
                train.episodes((seed, 10, "teacher"))
        with self.assertRaises(ValueError):
            train.episodes((201, 10, "small"))

    def test_mirror_moves_all_gates_and_goal(self):
        def positions(reflected):
            text = train.course(1401, 10, reflected)
            return [tuple(map(float, re.search(
                rf"  object id {i} .*\n(?:  tags .*\n)?  shape .* position (\S+) (\S+) (\S+)", text).groups()))
                    for i in (16, 63, 64, 65, 66, 67, 68, 69, 70, 71)]
        self.assertEqual(positions(True), [(x, y, -z) for x, y, z in positions(False)])

    def test_open_path_and_side_obstacle(self):
        command = runtime["Command"](.4, 0.)
        obs = runtime["Observer"]()
        obs.yaw = obs.age = 0.
        self.assertEqual(runtime["Guard"]().step(command, obs, .4, 0.), command)
        for side in (-1, 1):
            obs.hits = [(side*atan2(.2, .6)*6/pi, 1.-hypot(.6, .2)/3.)]
            v, w = runtime["Guard"]().step(command, obs, .4, 0.)
            self.assertLess(v, command.linear_mps)
            self.assertLess(w*side, 0.)

    def test_no_clear_heading_stops_navigation(self):
        obs = runtime["Observer"]()
        obs.yaw = obs.age = 0.
        obs.hits = [(i, .8) for i in range(12)]
        self.assertEqual(runtime["Guard"]().step((.3, -.2), obs, .3, 0.), (0., 0.))

    def test_stale_lidar_and_docking_clear_memory(self):
        p = runtime["Pilot"]()
        q = (1., 0., 0., 0.)
        scan = {"sample_ns": 1, "ranges": [-1.]*360}
        p.step(0., 0., (5., 0., 0.), scan, q, 0., .02)
        self.assertIsNotNone(p.policy)
        p.policy.state[0] = 1.
        p.step(0., 0., (.5, 0., 0.), scan, q, 0., .02)
        self.assertIsNone(p.policy)
        p.step(0., 0., (5., 0., 0.), scan, q, 0., .02)
        self.assertFalse(any(p.policy.state))
        p.policy.past = [[0.]*16]
        p.observer.age = .55
        self.assertEqual(p.step(0., 0., (5., 0., 0.), scan, q, 0., .02), (0., 0.))
        self.assertIsNone(p.policy)


@unittest.skipUnless(find_spec("torch"), "PyTorch is optional outside training")
class TorchTests(unittest.TestCase):
    def test_gru_and_history_match_torch_every_four_ticks(self):
        import torch
        torch.manual_seed(91)
        x = torch.randn(20, 16)
        for kind in ("history", "gru"):
            net = train.model(kind)
            weights = runtime["check_network"](train.export(kind, net))
            data = x
            if kind == "history":
                data = torch.cat([x[(torch.arange(len(x))-lag).clamp_min(0)]
                                  for lag in train.LAGS], dim=1)
            expected = net(data[None])[0].detach()
            policy = runtime["Policy"]()
            for row, (v, w) in zip(x, expected.tolist()):
                for tick in range(4):
                    inputs = row.tolist() if tick == 0 else [0.]*16
                    command = policy.step(inputs, weights, 1/60, None, 0.)
                    self.assertAlmostEqual(command[0], .4416*max(0., min(1., v)), places=6)
                    self.assertAlmostEqual(command[1], 1.887*max(-1., min(1., w)), places=6)

    def test_windows_score_each_frame_once_and_never_cross_episodes(self):
        sequences = [[[i]*18 for i in range(n)] for n in (1, 47, 48, 49, 75, 128)]
        x, y, mask = train.windows(sequences, True)
        self.assertEqual(y[mask][:, 0].tolist(), [r[0] for seq in sequences for r in seq])
        for offset, lag in enumerate(train.LAGS):
            self.assertEqual(x[mask][:, 16*offset].tolist(),
                             [max(0, r[0]-lag) for seq in sequences for r in seq])
