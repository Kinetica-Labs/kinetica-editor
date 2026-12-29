"""Verify that the operator cuts on actual mission events and never writes a body."""

import runpy
import unittest
from pathlib import Path
from unittest.mock import Mock

Director = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / "examples/ros2/depz_yard/director.py")
)["YardDirector"]


class YardDirectorTest(unittest.TestCase):
    def setUp(self):
        self.ed = Mock(spec=["view_look", "view_through", "view_debug"])
        self.director = Director()
        self.actors = {name: [0.4, 0.7, -2.5] for name in ("Husky", "Go2", "E58")}

    def frame(self, time, launch=None, clear=None):
        self.director.frame(
            self.ed, time, self.actors, {"launch": launch, "clear": clear}
        )
        return self.director.through

    def test_late_departure(self):
        self.assertEqual(self.frame(16), 0)
        self.assertEqual(self.frame(18, 16), 0)
        self.assertEqual(self.frame(20, 16), 4031)
        self.assertEqual(self.frame(21, 16), 4031)
        self.assertEqual(self.ed.view_through.call_count, 2)
        self.assertEqual(self.frame(23, 16, 21), 0)
        self.assertEqual(self.frame(26, 16, 21), 2059)
        self.assertEqual(self.frame(29, 16, 21), 0)
        self.assertEqual(
            [c["sensor"] for c in self.director.cuts if c["sensor"]], [4031, 2059]
        )

    def test_debug_inserts(self):
        self.frame(4)
        self.frame(4.1)
        self.ed.view_debug.assert_called_once_with(
            colliders=True, contacts=True, sensors=False, stride=17
        )
        self.frame(6)
        self.assertEqual(self.director.through, 4031)
        self.ed.view_debug.assert_called_with(
            colliders=False, contacts=False, sensors=False, stride=17
        )
        self.frame(19, 17)
        self.ed.view_debug.assert_called_with(
            colliders=False, contacts=False, sensors=True, stride=17
        )
        self.frame(24, 17, 22)
        self.ed.view_debug.assert_called_with(
            colliders=True, contacts=True, sensors=True, stride=17
        )
        self.frame(27, 17, 22)
        self.assertEqual(self.director.through, 2059)
        self.ed.view_debug.assert_called_with(
            colliders=False, contacts=False, sensors=False, stride=17
        )
        self.frame(30, 17, 22)
        self.frame(32, 17, 22)
        self.assertTrue(self.director.cuts[-2]["layers"]["contacts"])
        self.assertFalse(self.director.cuts[-1]["layers"]["contacts"])
        self.assertEqual(self.director.cuts[-2]["shot"], self.director.cuts[-1]["shot"])

    def test_close_up_and_final_wide(self):
        self.actors["Lumi"] = [1.04, 0.05, 3.13]
        self.frame(30, 11.63, 15.63)
        self.assertEqual(self.director.shot, "Баланс")
        self.assertAlmostEqual(self.ed.view_look.call_args.kwargs["target"][0], 1.04)
        self.frame(34, 11.63, 15.63)
        self.assertEqual(self.director.shot, "Терминал")
        self.assertGreater(self.ed.view_look.call_args.kwargs["eye"][1], 4)

    def test_smoothing_does_not_modify_actor(self):
        self.frame(2)
        self.actors["Husky"] = [1, 2, 3]
        self.frame(2.05)
        self.assertEqual(self.actors["Husky"], [1, 2, 3])
        self.assertGreater(self.director.track["Husky"][0], 0.4)
        self.assertLess(self.director.track["Husky"][0], 1)

    def test_lumi_waits_for_measured_release_in_the_detour(self):
        self.actors["Lumi"] = [-1.65, 0.05, 1.57]
        event = {"bypass": True, "launch": 22.0, "clear": 26.0, "lumi": None}
        self.director.frame(self.ed, 49.0, self.actors, event)
        self.assertEqual(self.director.shot, "Цель")
        event["lumi"] = 50.0
        for time, shot in [
            (50, "Люми · старт"),
            (55.1, "Люми · баланс"),
            (70, "Люми · финиш"),
            (74, "Терминал"),
        ]:
            self.director.frame(self.ed, time, self.actors, event)
            self.assertEqual(self.director.shot, shot)
            self.assertEqual(self.director.layers["contacts"], time == 55.1)
