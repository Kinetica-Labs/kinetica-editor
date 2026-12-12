"""The laws of the editor's operations (tools/op_algebra.py) in kinetica-core: every edit runs on the fixture with the
arguments its schema and recipe give (a new operation without them is caught here), a sample of pairs keeps the laws -
inverse, iso, words - the check itself catches an undo that gives nothing back; the walks of the automaton cover every ordered triple of
actions, and two of them keep the laws; no infinity or NaN in any number field crosses an operation's door."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import op_algebra  # noqa: E402


class OpAlgebra(unittest.TestCase):
    def test_invalid_batch_field_matches_direct_refusal_and_rolls_back(self):
        with op_algebra.ke.Scene() as scene:
            ed = scene.ed
            before = ed.scene_get()["text"]
            invalid = {"shape": "box", "raduis": 0.5}
            with self.assertRaisesRegex(op_algebra.ke.OperationError, "raduis"):
                ed.scene_add(**invalid)
            with self.assertRaisesRegex(op_algebra.ke.OperationError, "raduis"):
                ed.scene_batch(ops=[{"op": "scene_add", "args": {"shape": "box"}},
                                    {"op": "scene_add", "args": invalid}])
            self.assertEqual(ed.scene_get()["text"], before)

    def test_pendulum_limit_and_undo(self):
        with op_algebra.ke.Scene() as scene:
            ed = scene.ed
            support = ed.scene_add(shape="box", size=[0.1, 0.1, 0.1], position=[0, 2, 0], role="rigid", fixed=True)["id"]
            beam = ed.scene_add(shape="box", size=[0.9, 0.08, 0.08], position=[0.45, 2, 0], role="rigid")["id"]
            joint = ed.assembly_joint(a=beam, b=support, type="hinge", anchor=[0, 2, 0], axis=[0, 0, 1])["id"]
            original = ed.scene_get(id=joint)["text"]
            self.assertTrue(ed.assembly_check()["clean"])

            def swing():
                peak = 0.0
                for _ in range(60):
                    ed.sim_step(frames=1, state=False)
                    channels = ed.sim_measure(joints=[joint])["channels"]
                    angle = next(c["value"] for c in channels if c["id"] == f"{joint}/rx coordinate")
                    peak = max(peak, abs(angle))
                ed.sim_stop()
                return peak

            ed.scene_set(id=joint, line="limit rx", values=["lower", -0.25, "upper", 0.25])
            limited = ed.scene_get(id=joint)["text"]
            peak = swing()
            self.assertGreater(peak, 0.24)
            self.assertLess(peak, 0.26)
            ed.scene_set(id=joint, line="free rx", values=[])
            self.assertEqual(ed.scene_get(id=joint)["text"], original)
            ed.edit_undo()
            self.assertEqual(ed.scene_get(id=joint)["text"], limited)
            ed.edit_redo()
            self.assertGreater(swing(), 1.0)

    def test_every_scene_is_built_again_by_operations(self):
        # Each authored object must be reconstructed by commands from an empty graph.
        r = op_algebra.reach()
        self.assertEqual(r["holes"], {})
        self.assertEqual(r["same"], r["blocks"])

    def test_every_edit_runs_and_the_laws_hold(self):
        r = op_algebra.run(sample=40)
        refused = {n: s["error"] for n, s in r["singles"].items() if not s["ok"]}
        self.assertEqual(refused, {}, "an edit refused on the fixture: give it a RECIPE in tools/op_algebra.py")
        self.assertEqual(r["laws"], [])

    def test_a_broken_undo_is_caught(self):
        real = op_algebra.Bench.back
        calls = []

        def once_broken(bench):  # the first put-back gives nothing back: the inverse law must say so
            calls.append(1)
            return bench.text() == bench.base if len(calls) == 1 else real(bench)
        op_algebra.Bench.back = once_broken
        try:
            r = op_algebra.run(sample=1)
        finally:
            op_algebra.Bench.back = real
        self.assertEqual([l["law"] for l in r["laws"]][:1], ["inverse"])

    def test_no_number_that_is_no_number_crosses_a_border(self):
        """Infinity and NaN in every number field of every operation: refused in words, never written into the scene,
        never in Box3D - before the door they crashed the core 12 times and wrote inf into 73 scenes."""
        r = op_algebra.poison()
        self.assertGreater(r["calls"], 300)
        self.assertEqual(r["accepted"], 0)
        self.assertEqual(r["laws"], [])
        # numbers held but no world means (1e20 m, a wheel of 1e-30 m): accepted or refused, never a crash, never inf
        self.assertEqual(op_algebra.poison(op_algebra.HUGE)["laws"], [])

    def test_the_walks_cover_every_ordered_triple(self):
        walks = op_algebra.sequence_cover(9, seed=3)
        seen = {(a, b, c) for w in walks for i, a in enumerate(w) for j, b in enumerate(w[i + 1:], i + 1) for c in w[j + 1:]}
        self.assertEqual(len(seen), 9 * 8 * 7)
        self.assertGreaterEqual(len(walks), 6)  # a walk holds each set of three in one of its 6 orders
        self.assertLess(len(walks), 30)          # yet a handful of walks, not the 504 triples one by one

    def test_a_short_walk_keeps_the_laws(self):
        r = op_algebra.walk(limit=2)
        self.assertEqual(r["laws"], [])
        self.assertGreater(len(r["states"]), 3)  # the walk leaves the fixture's class


if __name__ == "__main__":
    unittest.main()
