"""Regression checks for course splits, expert labels and the exported DAgger controller."""
import json
from math import pi
import runpy
from types import SimpleNamespace
import unittest

import dagger_slalom as d
from graph_algebra import Graph


class DaggerTests(unittest.TestCase):
    def test_holdout_is_not_available_for_labels(self):
        seeds = [*d.TRAIN, *d.VAL, *d.TEST]
        self.assertEqual(len(seeds), len(set(seeds)))
        layouts = [d.geometry(k, p) for split in (d.TRAIN, d.VAL, d.TEST) for k, p in split.items()]
        self.assertEqual(len(layouts), len(set(layouts)))
        for seed in (*d.VAL, *d.TEST):
            with self.assertRaises(ValueError):
                d.label(seed)

    def test_noise_only_changes_horizontal_receiver(self):
        scene = d.geometry(303, d.TEST[303])
        self.assertEqual(d.noisy_scene(scene, 0), scene)
        for cm in (2, 10, 25):
            variant = d.noisy_scene(scene, cm)
            changes = [b for a,b in zip(scene.splitlines(), variant.splitlines()) if a != b]
            self.assertEqual(len(changes), 2)
            self.assertIn("gnss noise 1", changes[0])
            self.assertIn(f"h_acc_m {cm/100:g} v_acc_m 0 vel_acc_m_s 0 corr_s 1", changes[1])

    def test_reflection_preserves_x_and_swaps_lidar_sides(self):
        sample = ([3., -1., *range(12)], pi/6)
        values, direction = d.mirrored(sample)
        self.assertEqual(values, [3., 1., 0, *range(11, 0, -1)])
        self.assertEqual(direction, -pi/6)
        self.assertEqual(d.mirrored((values, direction)), sample)

    def test_expert_direction_uses_visible_segment(self):
        expert = runpy.run_path(str(d.TEACHER))
        nav = SimpleNamespace(path=[(0, 8), (20, 0)], blocked={(10, 0)}, age=0.)
        row = {"fix": [0., .3, 0.], "goal": [2., 1., 0.]}
        self.assertAlmostEqual(d.expert_label(expert, nav, row), pi/2)
        nav.blocked.clear()
        self.assertAlmostEqual(d.expert_label(expert, nav, row), 0.)
        nav.age = .6
        self.assertIsNone(d.expert_label(expert, nav, row))

    def test_demo_deploys_only_student_graph(self):
        scene = d.BASE.with_name("two_wheels_dagger.kscene")
        expected = d.noisy_scene(d.geometry(300, d.TEST[300]), 2)
        self.assertEqual(scene.read_text(encoding="utf-8"), expected.replace("noise 1 seed 0", "noise 1 seed 300"))
        folder = scene.with_suffix(".kscene.graph")
        graph = Graph.read(json.loads(folder.with_suffix(".graph.json").read_bytes()))
        self.assertNotIn(25, graph.nodes)
        network = json.loads((folder / "network.json").read_bytes())
        runpy.run_path(str(folder / "student.py"))["check_network"](network)
        self.assertEqual(sum(len(b) + sum(map(len, w)) for w, b in network), 512)
        self.assertNotEqual(network, json.loads(d.ds.STUDENT.with_name("network.json").read_bytes()))
