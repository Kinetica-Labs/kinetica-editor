"""Check the sensor-only slalom observer, deployed graph and training noise."""
from importlib.util import find_spec
import json
from math import cos, hypot, pi, sin
import runpy
import unittest
from unittest.mock import patch

import eval_slalom_fusion as ev
from graph_algebra import Graph

SCENE = ev.d.BASE.with_name("two_wheels_fused.kscene")
FOLDER = SCENE.with_suffix(".kscene.graph")
IDENTITY = (1., 0., 0., 0.)
EMPTY = {"sample_ns": 0, "ranges": [-1.]*360}
LOC = runpy.run_path(str(FOLDER/"localize.py"))


class LocalizerTests(unittest.TestCase):
    def test_start_uses_measured_fix_and_restart_forgets_history(self):
        run = LOC["compute"]
        for x, z in ((2., 1.), (-1., 7.)):
            self.assertEqual(run((x, .3, z), IDENTITY, 0., 0., EMPTY, dt=0.), (x, z))
            moved = run((x, .3, z), IDENTITY, -1., 0., EMPTY, dt=1/60)
            self.assertAlmostEqual(moved.pos_x, x+.3)
            self.assertAlmostEqual(moved.pos_z, z)

    def test_relative_encoder_cancels_pitch_and_handles_pi_wrap(self):
        tracker = LOC["Localizer"]((0., 0., 0.), pi-.01, 0.)
        tracker.predict(-pi+.01, -1., 1/60)
        self.assertAlmostEqual(tracker.state[0], -.3)
        self.assertAlmostEqual(tracker.state[1], 0.)
        run = LOC["compute"]
        fix = (1., .3, 2.)
        run(fix, IDENTITY, 0., 0., EMPTY, dt=0.)
        self.assertEqual(run(fix, IDENTITY, -.09, .09, EMPTY, dt=1/60), (1., 2.))

    def test_stale_fix_is_not_an_independent_observation(self):
        tracker = LOC["Localizer"]((3., 0., 4.), 0., 0.)
        for _ in range(12):
            tracker.predict(0., 0., 1/60)
            tracker.update((3., 4.))
        self.assertEqual(tracker.count, 0)
        self.assertAlmostEqual(tracker.age, .2)
        tracker.update((3.1, 4.2))
        self.assertEqual(tracker.count, 1)
        self.assertEqual(tracker.age, 0.)

    def test_stationary_coloured_noise_and_covariance(self):
        tracker = LOC["Localizer"]((0., .3, 0.), 0., 0.)
        errors = []
        for i in range(1, 1501):
            tracker.predict(0., 0., 1/30)
            tracker.update((.20*sin(.08*i), .17*sin(.15*i)))
            errors.append(hypot(*tracker.state[:2]))
        self.assertLess(sum(errors[-300:])/300, .05)
        for i in range(5):
            self.assertGreaterEqual(tracker.p[i][i], 0.)
            for j in range(5):
                self.assertAlmostEqual(tracker.p[i][j], tracker.p[j][i], places=10)
                self.assertLessEqual(tracker.p[i][j]**2, tracker.p[i][i]*tracker.p[j][j]+1e-14)

    def test_straight_wall_corrects_heading_once_per_scan(self):
        yaw = .06
        q = (cos(yaw/2), 0., -sin(yaw/2), 0.)
        ranges = [2./cos(i*pi/180-pi) if abs(i-180)<55 else -1 for i in range(360)]
        self.assertIsNone(LOC["wall_yaw"](EMPTY["ranges"], q))
        self.assertAlmostEqual(LOC["wall_yaw"](ranges, q), -yaw)
        tracker = LOC["Localizer"]((0., .3, 0.), yaw, 0.)
        scan = {"sample_ns": 42, "ranges": ranges}
        tracker.align(scan, q)
        once = tracker.state[:]
        self.assertLess(abs(once[2]+yaw), .01)
        tracker.align(scan, q)
        self.assertEqual(once, tracker.state)


class ExperimentTests(unittest.TestCase):
    def test_no_chassis_position_or_teacher_wires(self):
        doc = json.loads(FOLDER.with_suffix(".graph.json").read_bytes())
        graph = Graph.read(doc)
        self.assertNotIn(25, graph.nodes)
        self.assertEqual({a for a, b in graph.edges.values() if b == 26}, {1, 14, 22, 24})
        self.assertEqual({a for a, b in graph.edges.values() if b == 17}, {1, 16, 24, 26})
        self.assertFalse(any(a == 18 for a, b in graph.edges.values()))
        worker = runpy.run_path(str(ev.d.ds.ROOT/"clients/python/kinetica/node_worker.py"))
        for node in doc["nodes"]:
            if node["type"] != "code":
                continue
            spec = worker["signature"]((FOLDER/node["file"]).read_text(encoding="utf-8"))
            self.assertEqual(node["inputs"], spec["names"])
            for key in ("channels", "outputs", "returns"):
                self.assertEqual(node[key], spec[key])
        network = json.loads((FOLDER/"network.json").read_bytes())
        runpy.run_path(str(FOLDER/"student.py"))["check_network"](network)

    def test_fresh_courses_are_disjoint(self):
        self.assertTrue(set(ev.SPLITS["fresh"]).isdisjoint({*ev.d.TRAIN, *ev.d.VAL, *ev.d.TEST}))

    def test_deployed_scene_uses_retrained_weights_and_noisy_receiver(self):
        layout = ev.d.noisy_scene(ev.d.geometry(303, ev.d.TEST[303]), 25)
        self.assertEqual(SCENE.read_text(encoding="utf-8"), layout.replace("noise 1 seed 0", "noise 1 seed 303"))
        self.assertNotEqual(ev.SAVED.read_bytes(), ev.ROBUST.read_bytes())
        report = dict(status="timeout", gates=3, time_s=75., error_m=.10)
        with patch.object(ev.d.ds, "rollout", return_value=json.dumps(report)) as run, patch("builtins.print"):
            for mode, weights, name, fused in (("--dagger", ev.SAVED, "dagger", False),
                                               ("--fused", ev.ROBUST, "robust", True)):
                ev.run((1401, SCENE, 25, name, fused, ev.ROBUST))
                run.assert_called_with(1401, mode, weights, "--metrics", "--course", SCENE)

    @unittest.skipUnless(find_spec("torch"), "training dependency")
    def test_augmentation_keeps_empty_lidar_sectors_and_original_examples(self):
        import torch
        with torch.random.fork_rng(devices=[]):
            torch.manual_seed(8)
            inputs = torch.zeros(64, 14)
            inputs[:, 2:6] = .5
            before = inputs.clone()
            noisy = ev.d.noisy_inputs(inputs)
            self.assertTrue(torch.equal(inputs, before))
            self.assertTrue(torch.equal(inputs[:, 6:], noisy[:, 6:]))
            self.assertTrue(torch.any(noisy[:, :2] != 0))
            self.assertTrue(torch.any(torch.all(noisy == before, dim=1)))
            self.assertTrue(torch.all((noisy[:, 2:] >= 0) & (noisy[:, 2:] <= 1)))
