"""Check course coverage, sampling balance, isolation and the direct planner baseline."""
from collections import Counter
from importlib.util import find_spec
import json
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import train_slalom_coverage as bench

rec = bench.rec


class CourseTests(unittest.TestCase):
    def test_full_factorial(self):
        cells = set()
        for c in bench.TRAIN.values():
            widths = tuple((round(g * 10000) - 15500) // 1000 for g in c["gaps"])
            self.assertTrue(all(0 <= w < 4 for w in widths))
            cells.add((c["pattern"], *widths))
        self.assertEqual((len(bench.TRAIN), len(cells)), (512, 512))
        self.assertEqual(list(bench.training_courses()), list(bench.TRAIN.values()))
        for data, size in ((bench.TRAIN, 512), (bench.VALID, 16), (bench.TEST, 64)):
            self.assertEqual(Counter(c["pattern"] for c in data.values()),
                             {pattern: size//8 for pattern in rec.PATTERNS})
            self.assertEqual(Counter(c["cm"] for c in data.values()),
                             {cm: size//4 for cm in (3, 8, 14, 20)})

    def test_no_leaks(self):
        self.assertEqual(len(bench.TRAIN.keys() | bench.VALID.keys() | bench.TEST.keys()), 592)
        with self.assertRaises(ValueError):
            rec.rank([dict(seed=x) for x in bench.TEST], bench.VALID)
        for seed in (next(iter(bench.TEST)), next(iter(bench.VALID))):
            path = bench.OUT / f"{seed}.kscene"
            for requested in (seed, next(iter(bench.TRAIN))):
                with self.assertRaises(ValueError):
                    bench.rollout(requested, path, None, True)

    def test_refuse_changed_geometry(self):
        c = next(iter(bench.TRAIN.values()))
        with TemporaryDirectory() as root, patch.object(bench, "OUT", Path(root)):
            original = bench.course(c)
            self.assertEqual(bench.course(c), original)
            with self.assertRaises(ValueError):
                bench.course(dict(c, gaps=[1.66]*3))
            self.assertEqual(original.read_text(), rec.scene(c["seed"], c))


@unittest.skipUnless(find_spec("numpy"), "Optional training dependency")
class DatasetTests(unittest.TestCase):
    def test_uniform_courses_even_with_timeouts(self):
        import numpy as np
        lengths = [10, 4, 27, 400]
        ids = bench.balanced_indices(lengths, 800, np.random.default_rng(5))
        offset = 0
        for col, n in enumerate(lengths):
            self.assertEqual(sorted(ids[:n, col]), list(range(offset, offset+n)))
            self.assertTrue(np.all((ids[:, col] >= offset) & (ids[:, col] < offset+n)))
            offset += n
        with self.assertRaises(ValueError):
            bench.balanced_indices(lengths, 399, np.random.default_rng(5))

    def test_reuse_and_invalidate_compact_cache(self):
        import numpy as np
        c = next(iter(bench.TRAIN.values()))
        seed = c["seed"]
        with TemporaryDirectory() as root, patch.object(bench, "OUT", Path(root)), \
                patch.object(bench, "TRAIN", {seed: c}), \
                patch.object(bench, "rollout", return_value=({"status": "finish"}, [])) as run, \
                patch.object(rec, "label_scans", return_value=np.ones((2, 73))):
            (bench.OUT / "demo").mkdir()
            model = bench.OUT / "demo.json"
            model.write_text("[1]")
            args = (seed, "demo", *bench.source_model("demo"))
            self.assertEqual(bench.collect(*args), bench.collect(*args))
            run.assert_called_once()
            self.assertEqual(next(bench.load_samples("demo")).shape, (2, 73))
            model.write_text("[2]")
            with self.assertRaises(ValueError):
                next(bench.load_samples("demo"))
            with self.assertRaises(ValueError):
                bench.collect(seed, "demo", *bench.source_model("demo"))

    @unittest.skipUnless(find_spec("skimage") and find_spec("scipy"), "Optional planner packages")
    def test_labels_and_runtime_grid_score_the_same_directions(self):
        import numpy as np
        node = runpy.run_path(str(rec.FOLDER/"student.py"))
        ranges = [-1.] * 360
        ranges[172:189] = [1.5] * 17
        q = (1., 0., 0., 0.)
        row = dict(goal=[6., 0., 0.], pos_x=0., pos_z=0., scan=dict(ranges=ranges), attitude=q)
        sample = rec.label_scans([json.dumps(row)])[0]
        hits = node["points"](ranges, q)
        np.testing.assert_allclose(sample[:36], node["ring_of"](hits, 0.))
        scores = rec.target_values(hits, 0., 6., np.asarray(node["VECTORS"]))
        np.testing.assert_allclose(sample[37:], scores)
        # Two points in the same sector, the farther one is hidden by the ring.
        self.assertEqual(node["ring_of"]([(0., .6), (.01, .4)], 0.),
                         node["ring_of"]([(0., .6)], 0.))
