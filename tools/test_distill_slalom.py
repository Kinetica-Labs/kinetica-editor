"""Verify the deployed neural policy, the signal boundary and the dataset split."""
import json
import math
from pathlib import Path
import re
import runpy
from tempfile import TemporaryDirectory
import unittest
from itertools import combinations
from unittest.mock import patch

import check_slalom_transfer as transfer
import distill_slalom as ds
from graph_algebra import Graph


class CourseTests(unittest.TestCase):
    def setUp(self):
        self.text = transfer.SCENE.read_text(encoding="utf-8")

    def test_mirror_and_target_change_are_independent_involutions(self):
        flip = transfer.transform
        self.assertEqual(flip(self.text, "original"), self.text)
        for name in ("goal", "mirror", "reflected"):
            self.assertNotEqual(flip(self.text, name), self.text)
            self.assertEqual(flip(flip(self.text, name), name), self.text)
        self.assertEqual(flip(flip(self.text, "goal"), "mirror"), flip(self.text, "reflected"))

    def test_wall_trim_and_collider_move_together(self):
        def positions(text):
            return {int(i): tuple(map(float, (x, z))) for i, x, z in re.findall(
                r"object id (\d+).*?\n  tags lidar-course\n  shape box .*? position (\S+) \S+ (\S+)", text)}
        original = positions(self.text)
        shifted = positions(transfer.transform(self.text, "shifted"))
        reflected = positions(transfer.transform(self.text, "mirror"))
        one_side = positions(transfer.transform(self.text, "same-side"))
        for i in range(63, 72):
            x, z = original[i]
            self.assertEqual(reflected[i], (x, -z))
            self.assertEqual(one_side[i], (x, -z if 66 <= i <= 68 else z))
            self.assertAlmostEqual(shifted[i][0]-x, (.35, -.30, .25)[(i-63)//3])
            self.assertEqual(shifted[i][1], z)

    def test_independent_export_preserves_the_student(self):
        with TemporaryDirectory() as tmp, patch.object(transfer, "OUT", Path(tmp)):
            scene = transfer.export("reflected")
            directory = scene.with_suffix(".kscene.graph")
            self.assertTrue(directory.with_suffix(".graph.json").is_file())
            for name in ("network.json", "student.py", "balance.py", "fusion.py"):
                self.assertEqual((directory/name).read_bytes(), (ds.STUDENT.parent/name).read_bytes())
            link = re.search(r'texture .*?file "([^"]+)"', scene.read_text(encoding="utf-8"))
            self.assertTrue((scene.parent / link[1]).is_file())


class DistillationTests(unittest.TestCase):
    def setUp(self):
        self.student = runpy.run_path(str(ds.STUDENT))

    def test_student_graph_has_no_teacher_or_truth_input(self):
        graph_file = ds.STUDENT.parent.with_suffix(".graph.json")
        doc = json.loads(graph_file.read_text(encoding="utf-8"))
        graph = Graph.read(doc)
        self.assertNotIn(25, graph.nodes)
        self.assertEqual({n["file"] for n in doc["nodes"] if n["type"] == "code"},
                         {"student.py", "balance.py", "fusion.py"})
        self.assertEqual({edge for edge in graph.edges if 17 in (edge[0], edge[2])},
                         {(1, 3, 17, 3), (14, 0, 17, 0), (16, 0, 17, 1), (24, 0, 17, 2),
                          (17, 0, 4, 0), (17, 1, 4, 1)})

    def test_splits_do_not_share_runs(self):
        for a, b in combinations([ds.TRAIN, ds.VALIDATION, ds.SELECTION, ds.TEST, transfer.SEEDS], 2):
            self.assertTrue(set(a).isdisjoint(b))

    def test_export_matches_ports_and_direction_grid(self):
        net = json.loads(ds.STUDENT.with_name("network.json").read_text())
        count = 14
        for weights, bias in net:
            self.assertEqual(len(weights), len(bias))
            self.assertTrue(all(len(row) == count for row in weights))
            count = len(bias)
        self.assertEqual(count, 16)
        features = self.student["features"](8.6, -.55, [(1., 0.), (-2., 0.)])
        self.assertEqual(len(features), 14)
        self.assertAlmostEqual(features[2], 2/3)
        self.assertAlmostEqual(features[8], 1/3)
        self.assertTrue(math.isfinite(self.student["infer"](features, net)))

    def test_circular_average_crosses_zero_without_a_half_turn(self):
        weights = [[0.] for _ in range(16)]
        logits = [30.] + [0.] * 14 + [30.]
        angle = self.student["infer"]([0.], [(weights, logits)])
        self.assertAlmostEqual(angle, -math.pi/16)

    def test_corrupt_export_is_rejected(self):
        net = json.loads(ds.STUDENT.with_name("network.json").read_text())
        net[0][0][0].pop()
        with self.assertRaises(ValueError):
            self.student["check_network"](net)

    def test_stop_on_hold_bad_fix_and_stale_lidar(self):
        compute = self.student["compute"]
        fix, goal = (0., .3, 0.), (8.6, 1., -.55)
        scan = {"sample_ns": 0, "ranges": [1.] * 360}
        attitude = (1., 0., 0., 0.)
        def step(position, dt=1/60):
            return compute(position, goal, scan, attitude, dt=dt)
        self.assertEqual(step(fix, 0.), (0., 0.))
        self.assertEqual(step(goal), (0., 0.))
        self.assertEqual(step((float("nan"), 0., 0.)), (0., 0.))
        self.assertNotEqual(step(fix), (0., 0.))
        for _ in range(35):
            cmd = step(fix)
        self.assertEqual(cmd, (0., 0.))
