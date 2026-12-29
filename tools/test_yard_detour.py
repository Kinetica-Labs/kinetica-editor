"""Guard the saved bypass, measured departure and top-only film titles."""

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

YARD = Path(__file__).resolve().parents[1] / "examples/ros2/depz_yard"
with patch.object(sys, "path", [str(YARD), *sys.path]):
    import detour
    from check import verify_detour
    from present import titles
    from yard import FLEET


class YardDetour(unittest.TestCase):
    def test_missing_propeller_stops_playback(self):
        detour.check_assets()
        with tempfile.TemporaryDirectory() as folder:
            scene = Path(folder) / "scenes" / "demo.kscene"
            scene.parent.mkdir()
            scene.write_text('  shape mesh file "../models/px4-x500/prop-cw.stl"\n')
            with self.assertRaisesRegex(FileNotFoundError, "prop-cw.stl"):
                detour.check_assets(scene)

    def test_route_and_stale_map(self):
        route = detour.route()
        self.assertEqual(route[0], list(detour.START))
        self.assertEqual(route[-1], list(detour.PARK))
        self.assertGreater(
            min(detour.distance_to_box((x, 0, z)) for x, z in route), 0.76
        )
        for key, replacement in [
            ("obstacles", []),
            ("planner", "old"),
            ("path", [[0, 0]]),
        ]:
            record = json.loads(detour.PLAN.read_text())
            record[key] = replacement
            with patch.object(detour, "PLAN") as plan:
                plan.read_text.return_value = json.dumps(record)
                with self.assertRaisesRegex(ValueError, "Stale detour map"):
                    detour.route()

    def test_moved_rotated_or_missing_crate(self):
        x, z, width, depth, height = detour.BOX
        values = {
            "position": [x, height / 2, z],
            "rotation": [0, 0, 0],
            "size": [width, height, depth],
        }
        ed = Mock()
        ed.scene_get.side_effect = lambda **kw: {"values": values[kw["key"]]}
        box = [{"id": detour.BOX_ID}]
        detour.check_box(ed, box)
        for key in values:
            with patch.dict(values, {key: [1, 2, 3]}), self.assertRaises(ValueError):
                detour.check_box(ed, box)
        with self.assertRaises(ValueError):
            detour.check_box(ed, [])

    def test_all_receivers_are_required_for_the_second_run(self):
        park = FLEET["Husky"][5]
        goal = (3.58, 0.8, -2.55)
        fixes = {
            i: {"position": p, "velocity": [0, 0, 0]}
            for i, p in [(1075, park), (4032, FLEET["E58"][5]), (2040, goal)]
        }
        ready = lambda: detour.ready_for_lumi(fixes, park, goal[::2])
        self.assertTrue(ready())
        self.assertFalse(detour.ready_for_lumi(fixes, park, None))
        for ident, fix in fixes.items():
            with patch.dict(fixes):
                del fixes[ident]
                self.assertFalse(ready())
            for change in (
                {"problem": "lost"},
                {"position": [0, 0, 0]},
                {"velocity": [0, 1, 0]},
            ):
                with patch.dict(fix, change):
                    self.assertFalse(ready())
        with patch.dict(fixes[4032], {"position": [2.35, 0.5, 1.2]}):
            self.assertFalse(ready())

    def test_early_motion_and_lost_payload_invalidate_a_take(self):
        goal = [3.58, 0.8, -2.55]
        trace = []
        for t, car in [
            (0, [-6.6, 0.28, -2.55]),
            (10, [-4.1, 0.28, -0.9]),
            (45, FLEET["Husky"][5]),
            (72, FLEET["Husky"][5]),
        ]:
            lumi = [-1.65, 0.05, 1.57] if t <= 45 else FLEET["Lumi"][5]
            actors = {"Husky": car, "Go2": goal, "E58": FLEET["E58"][5], "Lumi": lumi}
            trace.append({"t": t, "positions": actors, "deck": True, "belly": True})
        report = {
            "trace": trace,
            "dock": {"goal": goal},
            "stages": [{"bypass": True, "clear": 27, "lumi": 45}],
        }
        with patch("builtins.print"):
            verify_detour(report)
        with (
            patch.dict(trace[1]["positions"], {"Lumi": FLEET["Lumi"][5]}),
            self.assertRaisesRegex(RuntimeError, "Premature"),
        ):
            verify_detour(report)
        for key in ("belly", "deck"):
            with (
                patch.dict(trace[1], {key: False}),
                self.assertRaisesRegex(RuntimeError, "passenger"),
            ):
                verify_detour(report)

    def test_no_lower_third_or_progress_bar_in_narrated_cut(self):
        report = {
            "dock": {"count": 4},
            "detour": True,
            "trace": [{"t": 72}],
            "stages": [{"launch": 23.6, "clear": 27.6}],
            "cuts": [
                {"time": 0, "sensor": 0, "shot": "Экипаж"},
                {"time": 3, "sensor": 4031, "shot": "E58 · палуба"},
                {"time": 32, "sensor": 2059, "shot": "Go2 · взгляд"},
            ],
        }
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "titles.ass"
            titles(report, None, path)
            text = path.read_text()
        self.assertIn("KINETICA", text)
        self.assertIn("FPV", text)
        self.assertNotIn("Экипаж", text)
        for line in text.splitlines():
            if line.startswith("Dialogue:"):
                self.assertRegex(line, r"\\pos\(\d+,53\)")
                self.assertNotIn(r"\p1", line)
