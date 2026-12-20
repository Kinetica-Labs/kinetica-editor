"""Check neural gains, the Kinetica signal boundary and selection without a display."""
from argparse import Namespace
from collections import Counter
import json
from pathlib import Path
import random
import runpy
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import evolve_slalom as evo
from graph_algebra import Graph


class SlalomPolicyTests(unittest.TestCase):
    def setUp(self):
        self.compute = runpy.run_path(str(evo.POLICY))["compute"]
        self.weights = self.compute.__globals__

    def test_neutral_is_identity_and_disabled_commands_stay_disabled(self):
        self.weights["WEIGHTS"] = evo.NEUTRAL
        self.assertEqual(self.compute(-.65, .85, -.55, dt=1/60), (-.65, .85))
        for scale in (4., -4.):
            self.weights["WEIGHTS"] = [scale] * 26
            self.assertEqual(self.compute(0., 0., .8, dt=1/60), (0., 0.))
            self.assertEqual(self.compute(.5, .7, .2, dt=0.), (0., 0.))
            self.assertEqual(self.compute(.5, .7, float("nan"), dt=1/60), (0., 0.))
            drive, steer = self.compute(.65, -.85, .6, dt=1/60)
            self.assertTrue(.65 * .78 <= drive <= .65 * 1.22)
            self.assertTrue(-.85 * 1.15 <= steer <= -.85 * .85)
            self.assertEqual(self.compute(.65, .85, .6, dt=1/60), (drive, -steer))

    def test_speed_feedback_and_ablation(self):
        w = list(evo.NEUTRAL)
        w[3] = w[17] = 1.
        self.weights["WEIGHTS"] = w
        self.assertGreater(self.compute(.4, 0., .8, dt=1/60).drive,
                           self.compute(.4, 0., 0., dt=1/60).drive)
        self.weights["WEIGHTS"] = evo.FIXED
        self.assertEqual(self.compute(.4, .2, .8, dt=1/60), self.compute(.4, .2, 0., dt=1/60))

    def test_graph_only_reads_commands_and_fused_speed(self):
        doc = json.loads(evo.POLICY.parent.with_suffix(".graph.json").read_text(encoding="utf-8"))
        graph = Graph.read(doc)
        edges = {e for e in graph.edges if 25 in (e[0], e[2])}
        self.assertEqual(edges, {(17, 0, 25, 0), (17, 1, 25, 1), (22, 4, 25, 2),
                                 (25, 0, 4, 0), (25, 1, 4, 1)})
        names = {n["id"]: n for n in doc["nodes"]}
        self.assertEqual(names[22]["outputs"][4], "speed_mps")
        self.assertEqual(names[25]["file"], "policy.py")
        self.assertEqual(names[4]["inputs"][:2], ["throttle", "turn"])
        self.assertEqual(names[17]["outputs"], ["throttle", "turn"])

    def test_install_only_numbers_and_round_trip(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "policy.py"
            path.write_bytes(evo.POLICY.read_bytes())
            for bad in ([1.] * 25, [float("nan")] * 26, ["1"] * 26, [5] * 26, [True] * 26):
                with self.assertRaises(ValueError):
                    evo.install(bad, path)
            self.assertEqual(path.read_bytes(), evo.POLICY.read_bytes())
            evo.install(list(evo.FIXED), path)
            self.assertEqual(runpy.run_path(str(path))["WEIGHTS"], list(evo.FIXED))


class EvolutionTests(unittest.TestCase):
    def test_safety_dominates_time(self):
        trial = dict(time_s=75, gates=3, peak_tilt_rad=.85, error_m=.05)
        score = lambda status: evo.score(dict(trial, status=status))
        self.assertGreater(score("finish"), score("timeout"))
        for status in ("fall", "collision"):
            self.assertLess(score(status), score("timeout"))

    def test_elites_are_cached_and_validation_does_not_choose_parents(self):
        args = Namespace(seed=42, population=6, generations=3, jobs=2, runner=None,
                         train=[0], test=[8, 9])
        calls = Counter()

        def trial(runner, genome, seed):
            calls[genome, seed] += 1
            return dict(status="finish", time_s=50 - genome[0] * (1 if seed == 0 else -1),
                        gates=3, peak_tilt_rad=.1, error_m=.03)

        with patch.object(evo, "evaluate", trial), patch("builtins.print"):
            report = evo.train(args)
        self.assertEqual(report["weights"][0], max(g[0] for g, s in calls if s == 0))
        self.assertEqual(set(calls.values()), {1})
        self.assertEqual({g for g, s in calls if s != 0}, {evo.NEUTRAL, evo.FIXED, report["weights"]})
        self.assertEqual(report["evaluations"], 6 + 4 * 2 + 3 * 2)
        self.assertEqual(evo.breed(random.Random(1), [evo.NEUTRAL, evo.FIXED], .5),
                         evo.breed(random.Random(1), [evo.NEUTRAL, evo.FIXED], .5))
