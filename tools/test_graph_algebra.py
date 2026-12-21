"""Executable examples for the graph laws, using the two-wheel slalom fixture."""
import json
import math
from pathlib import Path
import runpy
import unittest

from graph_algebra import Graph, audit

SCENE = Path(__file__).resolve().parents[1] / "examples/scenes/two_wheels_challenge.kscene.graph"
NAV = [14, 17, 23, 24]
BALANCE = [2, 3, 7, 8, 22, 4]


class GraphLaws(unittest.TestCase):
    def setUp(self):
        self.doc = json.loads(Path(str(SCENE) + ".json").read_text(encoding="utf-8"))
        self.graph = Graph.read(self.doc)

    def test_five_views_and_isolated_observer(self):
        for groups, nodes, wires, rank in [
            ([], 15, 20, 7),
            ([NAV], 12, 17, 7),
            ([NAV, BALANCE], 7, 9, 4),
            ([NAV + [16], BALANCE], 6, 8, 4),
            ([NAV + BALANCE + [1]], 5, 3, 0),
        ]:
            with self.subTest(groups=groups):
                view = audit(self.graph, groups)
                self.assertEqual(view["visible"], dict(nodes=nodes, wires=wires, component_ranks=[rank, 0]))
                self.assertFalse(any(view["disconnected_wire_pairs"].values()))

    def test_identity_and_nested_projection_keep_wire_ids(self):
        g = self.graph
        self.assertEqual(g.project({}), g)
        inner = dict.fromkeys(NAV, "N")
        inner.update(dict.fromkeys(BALANCE, "B"))
        first = g.project(inner)
        self.assertEqual(sum(pair == ("N", "B") for pair in first.edges.values()), 2)
        self.assertEqual(sum(pair == (1, "N") for pair in first.edges.values()), 2)
        nested = first.project(dict.fromkeys(["N", "B", 1], "C"))
        self.assertEqual(nested, g.project(dict.fromkeys(NAV + BALANCE + [1], "C")))

    def test_false_feedback_from_grouping_disconnected_cards(self):
        view = audit(self.graph, [[14, 4]])
        self.assertEqual(view["visible"]["component_ranks"], [8, 0])
        gaps = view["disconnected_wire_pairs"]["G1"]
        self.assertEqual(len(gaps), 6)
        self.assertIn(((17, 0, 4, 0), (14, 0, 17, 0)), gaps)

    def test_pair_screen(self):
        self.assertEqual(self.graph.pair_audit(), dict(total=105, flagged=63, adjacent=15,
                                                       flagged_adjacent=[(1, 17), (1, 22), (1, 24)]))

    def test_path_functor_preserves_identities_and_composition(self):
        graph = self.graph
        for members in (NAV, BALANCE, [14, 4], NAV + BALANCE + [1]):
            owner = dict.fromkeys(members, "G")
            view = graph.project(owner)
            for n in graph.nodes:
                self.assertEqual(graph.project_path(owner, n, ()), (owner.get(n, n), ()))
            for u, (a, b) in graph.edges.items():
                for v, (c, _) in graph.edges.items():
                    if b != c:
                        continue
                    start, left = graph.project_path(owner, a, [u])
                    _, right = graph.project_path(owner, c, [v])
                    direct = graph.project_path(owner, a, [u, v])
                    self.assertEqual(direct, (start, left + right))
                    self.assertEqual(direct, view.project_path({}, *direct))

    def test_invalid_groups_and_multiple_writers(self):
        for groups in [[[1], [1]], [[2, 2]], [[999]], [[]]]:
            with self.assertRaises(ValueError):
                audit(self.graph, groups)
        self.doc["wires"].append({"from": 16, "out": 0, "to": 17, "in": 0})
        with self.assertRaisesRegex(ValueError, "multiple writers"):
            Graph.read(self.doc)

    def test_relabeling_and_layout(self):
        for n in self.doc["nodes"]:
            n.update(id=n["id"] + 100, name="renamed", x=0, y=0)
        for w in self.doc["wires"]:
            w["from"] += 100
            w["to"] += 100
        renamed = Graph.read(self.doc)
        self.assertEqual(renamed.summary(), self.graph.summary())
        self.assertEqual({(a-100, p, b-100, q) for a,p,b,q in renamed.edges}, set(self.graph.edges))

    def test_mirrored_turn_swaps_wheels_through_slew_saturation_and_reset(self):
        # Independent controller state, identical longitudinal inputs.
        left, right = [runpy.run_path(str(SCENE / "balance.py"))["compute"] for _ in range(2)]
        asymmetric = saturated = False
        for k in range(1200):
            args = dict(throttle=math.sin(k/40), pitch=.9 if k == 600 else .23*math.sin(k/15),
                        pitch_rate=.25*math.cos(k/15), wheel=k/120, wheel_rate=.5, dt=1/60)
            turn = .8*math.cos(k/25)
            a = left(turn=turn, **args)
            b = right(turn=-turn, **args)
            self.assertEqual(a, b[::-1])
            asymmetric |= a[0] != a[1]
            saturated |= max(map(abs, a)) == 6
        self.assertTrue(asymmetric and saturated)

    def test_swapping_same_type_inputs_is_not_a_symmetry(self):
        node = next(n for n in self.doc["nodes"] if n["id"] == 4)
        self.assertEqual(node["channels"][:2], ["value", "value"])
        for w in self.doc["wires"]:
            if w["from"] == 17 and w["to"] == 4:
                w["in"] = 1 - w["in"]
        self.assertEqual(Graph.read(self.doc).summary(), self.graph.summary())
        a, b = [runpy.run_path(str(SCENE / "balance.py"))["compute"] for _ in range(2)]
        drive = a(.5, 0., 0., 0., 0., 0., dt=1/60)
        turn = b(0., .5, 0., 0., 0., 0., dt=1/60)
        self.assertEqual(drive[0], drive[1])
        self.assertLess(turn[0] * turn[1], 0)


if __name__ == "__main__":
    unittest.main()
