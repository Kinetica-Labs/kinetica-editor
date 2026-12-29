"""Check procedural stair geometry and refusal of unsuitable transfer docks."""

import runpy
import unittest
from pathlib import Path
from unittest.mock import Mock

stairs = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / "examples/ros2/depz_yard/stairs.py")
)


def surfaces(seed=7):
    return [
        {"min": [a, 0, z - 0.8], "max": [b, h, z + 0.8], "size": [b - a, h, 1.6]}
        for a, b, h, z in stairs["make_steps"](seed, 0.3, -2.55, 4.2, 0.458)
    ]


class YardStairs(unittest.TestCase):
    def test_lower_stance_is_retained_while_braking(self):
        dock = stairs["geometry"](surfaces())
        flat = {key: 0.0 for key in stairs["CLIMB"]}
        profile = stairs["climb_profile"]
        self.assertEqual(profile(dock, dock["edge"], flat), flat)
        self.assertEqual(profile(dock, dock["lower_end"], flat), stairs["CLIMB"])
        self.assertEqual(profile(dock, dock["end"], flat), stairs["CLIMB"])

    def test_seeded_profiles_in_any_document_order(self):
        counts = set()
        for seed in range(60):
            rows = surfaces(seed)
            self.assertEqual(rows, surfaces(seed))
            dock = stairs["geometry"](reversed(rows))
            counts.add(dock["count"])
            self.assertAlmostEqual(dock["z"], -2.55)
            self.assertLess(dock["upper_start"] + 0.26, 3.58)
            self.assertAlmostEqual(
                dock["top"] - dock["height"], dock["count"] * dock["rise"]
            )
        self.assertEqual(counts, {3, 4, 5})

    def test_refuse_gap_high_step_narrow_corridor_and_flat_ground(self):
        for field, index, change in [
            ("min", 0, 0.1),
            ("max", 1, 0.1),
            ("min", 2, 1.2),
            ("size", 0, -0.2),
        ]:
            rows = surfaces()
            rows[1][field][index] += change
            with self.assertRaises(ValueError):
                stairs["geometry"](rows)
        rows = surfaces()
        rows[1]["max"][1] = rows[0]["max"][1]
        with self.assertRaises(ValueError):
            stairs["geometry"](rows)

    def test_absent_or_misaligned_dock(self):
        ed = Mock()
        ed.scene_list.return_value = {"objects": []}
        self.assertIsNone(stairs["inspect_dock"](ed))
        ed.scene_bounds.assert_not_called()
        rows = surfaces()
        ed.scene_list.return_value = {
            "objects": [{"id": i + 1} for i in range(len(rows))]
        }
        ed.scene_bounds.side_effect = [
            {"objects": rows},
            {"bounds": {"max": [0.52, 0.3, 0]}},
            {"bounds": {"center": [0, 0, 0]}},
        ]
        with self.assertRaisesRegex(ValueError, "not level"):
            stairs["inspect_dock"](ed)
