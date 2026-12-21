"""Unit checks of the assembly walk and an end-to-end check in a disposable Kinetica window."""
import os
from pathlib import Path
import sys
import unittest

import record_window_transcript as rec

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "plugins" / "explode"))
from assembly_layout import layout  # noqa: E402


def mesh(key, x=0, y=0):
    return dict(id=key, size=[0.1] * 3, position=[x, y, 0], opacity=1, fixed=False)


def joint(key, a, b):
    return [{"kind": "link.a", "from": key, "to": a}, {"kind": "link.b", "from": key, "to": b}]


class AssemblyLayout(unittest.TestCase):
    def test_cycle_and_independent_machine(self):
        rows = [mesh(i, i) for i in range(1, 7)]
        edges = joint(10, 1, 2) + joint(11, 2, 3) + joint(12, 3, 1) + joint(13, 4, 5)
        edges += joint(14, 3, 0) + joint(15, 4, 0)
        with self.assertRaises(ValueError):
            layout([], edges, [], rows)
        positions, count = layout([], edges, [11], rows)
        self.assertEqual(count, 3)
        self.assertEqual(sorted(p["id"] for p in positions), [1, 2, 3])
        self.assertEqual(layout([], list(reversed(edges)), [2], rows)[0], positions)

    def test_group_nested_mesh_and_fixed_base(self):
        nodes = [dict(id=11, kind="group"), dict(id=12, kind="group", parent=11),
                 dict(id=1, kind="entity", parent=11), dict(id=2, kind="entity", parent=12),
                 dict(id=3, kind="entity", parent=2)]
        rows = [mesh(1), mesh(2, y=0.2), mesh(3, y=0.2), mesh(4)]
        rows[0]["fixed"] = True
        rows[1]["opacity"] = 0
        offsets, count = layout(nodes, joint(20, 1, 2), [11], rows)
        self.assertEqual(count, 2)
        self.assertEqual(layout(nodes, joint(20, 1, 2), [3], rows)[0], offsets)
        by = {p["id"]: p["by"] for p in offsets}
        self.assertEqual(by[1], [0] * 3)
        self.assertEqual(by[2], by[3])
        self.assertGreater(by[2][1], 0)
        self.assertNotIn(4, by)

    def test_manual_set_concentric_and_single_mesh(self):
        rows = [mesh(i) for i in range(1, 5)]
        with self.assertRaises(ValueError):
            layout([], [], [1], rows)
        offsets, count = layout([], [], [1, 2, 3], rows)
        self.assertEqual(count, 3)
        self.assertEqual(len({tuple(o["by"]) for o in offsets}), 3)


@unittest.skipUnless((ROOT / "build/kinetica").is_file() and
                     (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")), "needs a built window and a display")
class ExplodedView(unittest.TestCase):
    def test_editor(self):
        window = rec.Window(0)
        self.addCleanup(window.wire.close)
        self.addCleanup(window.finish)

        def call(op, **args):
            result = window.call(op, args)
            self.assertTrue(result["ok"], result)
            return result

        def shifts():
            return {r["id"]: r["by"] for r in call("view_get_layout")["objects"] if any(r["by"])}

        call("scene_open", file=str(ROOT / "examples/scenes/ur5e.kscene"))
        call("selection_set", ids=[])
        original = call("scene_get")["text"]
        self.assertGreater(call("explode_adjust", seconds=0)["parts"], 2)
        first = shifts()
        self.assertTrue(first)
        self.assertEqual(original, call("scene_get")["text"])
        arm = next(o["id"] for o in call("scene_list")["objects"] if o["name"] == "UR5e рука")
        box = next(row for row in call("view_get_layout")["objects"] if row["id"] == arm)
        pixel = call("view_project", point=[p + d for p, d in zip(box["position"], box["by"])])
        call("ui_pointer", action="click", x=pixel["x"], y=pixel["y"])
        self.assertEqual(call("selection_get")["id"], arm)
        call("explode_adjust", seconds=0)
        # Reframing reconstructs the direction from single-precision eye and target.
        again = shifts()
        self.assertEqual(again.keys(), first.keys())
        for key in first:
            for x, y in zip(again[key], first[key]):
                self.assertAlmostEqual(x, y, delta=1e-6)
        for bad in [[dict(id=-1, by=[1, 2, 3])], [dict(id=next(iter(first)), by=[0, 2])],
                    [dict(id=next(iter(first)), by=[0, 0, 0])] * 2]:
            self.assertFalse(window.call("view_set_layout", {"offsets": bad})["ok"])
            self.assertEqual(shifts(), again)
        call("view_set_layout", offsets=[])
        self.assertFalse(shifts())
        call("explode_show")
        call("sim_play")
        self.assertFalse(window.call("view_set_layout", {"offsets": []})["ok"])
        call("sim_stop")
        self.assertFalse(shifts())
        self.assertEqual(original, call("scene_get")["text"])
        call("explode_adjust", seconds=0)
        call("scene_new")
        self.assertFalse(shifts())

        call("scene_open", file=str(ROOT / "examples/scenes/Lumi-Lab.kscene"))
        call("selection_set", ids=[])
        sensor = call("scene_list", kind="stereo")["objects"][0]["id"]

        def stereo_pair():
            result = call("sensor_frame", sensor=sensor, file=os.path.join(window.dir, "eyes"))
            return [Path(result[eye]).read_bytes() for eye in ("left", "right")]

        original_pair = stereo_pair()
        call("explode_adjust", seconds=0)
        self.assertTrue(shifts())
        self.assertTrue(stereo_pair() == original_pair, "layout changed the stereo images")


if __name__ == "__main__":
    unittest.main()
