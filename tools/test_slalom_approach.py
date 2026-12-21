"""Verify tournament isolation, pairing and the optional terminal controller."""
import json
import math
import unittest
from unittest.mock import patch

import compete_slalom_approach as duel


class TournamentTests(unittest.TestCase):
    def test_fresh_seeds(self):
        sets = [*map(set, (duel.bench.TRAIN, duel.bench.VALID, duel.bench.TEST,
                           duel.TUNE, duel.FINAL))]
        self.assertEqual(len(set.union(*sets)), sum(map(len, sets)))
        self.assertEqual((len(duel.TUNE), len(duel.FINAL)), (16, 64))
        with self.assertRaises(ValueError):
            duel.rank([dict(seed=k) for k in duel.FINAL])

    def test_exact_pairing(self):
        def results(flags):
            return [dict(seed=i, status="finish" if f else "timeout", time_s=45.)
                    for i, f in enumerate(flags)]
        base = results([1, 0, 0, 0, 0, 0, 0, 0])
        rival = results([1, 1, 1, 1, 1, 1, 1, 0])
        rival[0]["time_s"] = 42.
        score = duel.compare(base, rival[::-1])
        self.assertEqual(score["median_saved_s"], 3.)
        self.assertEqual(score["pairs"], dict(both=1, neither=1, base_only=0, rival_only=6))
        self.assertEqual(score["p_exact"], .03125)
        self.assertEqual(duel.compare(base, base)["p_exact"], 1.)
        with self.assertRaises(ValueError):
            duel.compare(base, rival[1:])
        with self.assertRaises(ValueError):
            duel.compare(base, [rival[0]]*len(rival))

    def test_genome_and_default_compatibility(self):
        node = duel.NODE
        weights = json.loads(duel.WEIGHTS.read_bytes())
        self.assertEqual(node["check_network"](weights), weights)
        initial = duel.INITIAL
        for a in initial.values():
            for b in initial.values():
                children = duel.offspring(a, b)
                self.assertEqual(children, duel.offspring(a, b))
                for child in children.values():
                    policy = node["check_network"]([*weights, child])
                    self.assertEqual(list(policy[:2]), weights)
        for invalid in (math.nan, math.inf, -1., 0., 1., True):
            broken = list(initial["base"])
            broken[4] = invalid
            with self.assertRaises(ValueError):
                node["check_network"]([*weights, broken])

    def test_only_terminal_control_changes(self):
        node = duel.NODE
        weights = json.loads(duel.WEIGHTS.read_bytes())
        scan = dict(sample_ns=1, ranges=[-1.]*360)

        def run(params):
            network = node["check_network"]([*weights, params] if params else weights)
            pilot = node["Pilot"]()
            with patch.dict(pilot.step.__globals__, NETWORK=network):
                return [pilot.step(0., 0., (d, 0., 0.), scan, (1., 0., 0., 0.), 0., 1/60)
                        for d in (1.0, .65, .02, .03, .06)]

        base, quiet = run(None), run(duel.INITIAL["quiet"])
        self.assertEqual(base, run(duel.INITIAL["base"]))
        self.assertEqual(base[:2], quiet[:2])
        self.assertGreater(base[2].linear_mps, 0.)
        self.assertEqual(quiet[2:4], [(0., 0.)]*2)
        self.assertGreater(quiet[-1].linear_mps, 0.)
