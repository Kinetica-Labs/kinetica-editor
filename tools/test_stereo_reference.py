"""Verify the one-way reference, front-only pose and independent LQR regulator."""
import importlib.util
import json
import math
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
from kinetica.node_worker import Program  # noqa: E402

SCENE = ROOT / "examples/scenes/depz/depz_stereo_reference.kscene"
GRAPH = Path(str(SCENE) + ".graph")


def program(name):
    file = GRAPH / name
    return Program(dict(path=str(file), source=file.read_text(encoding="utf-8")))


class StereoReference(unittest.TestCase):
    def test_only_stereo_reaches_the_guidance_loop(self):
        graph = json.loads(Path(str(GRAPH) + ".json").read_text(encoding="utf-8"))
        nodes = {node["id"]: node for node in graph["nodes"]}
        self.assertEqual([n["object"] for n in nodes.values() if n["type"] == "stereo"], [83])
        self.assertFalse(any(n["type"] in ("gnss", "lidar") for n in nodes.values()))
        sources = {n: set() for n in nodes}
        for w in graph["wires"]:
            self.assertNotIn(w["from"], (16, 18))
            sources[w["to"]].add(w["from"])
        self.assertEqual(sources[25], {23})
        self.assertEqual(sources[26], {25})
        self.assertEqual(sources[16], {26})
        self.assertEqual(sources[17], {25, 26})
        self.assertEqual(sources[7], {6, 17})
        self.assertEqual(sources[8], {7})
        self.assertEqual(sources[9], {7})
        scene = SCENE.read_text(encoding="utf-8")
        marker = scene.split("object id 16 ", 1)[1].split("\nend", 1)[0]
        self.assertIn("camera_ghost 1", marker)
        for forbidden in ("goal effector", "path speed", "collider", "rigid"):
            self.assertNotIn(forbidden, marker)

    def test_marker_is_the_reference_in_the_local_frame(self):
        node = program("reference.py")
        for i, (x, z, yaw) in enumerate(((0., 0., 0.), (.39, .58, 1.), (.8, .95, -3.14))):
            result = node.evaluate(dict(inputs=[x, z, yaw], ns=i * 16_666_667))
            angle, distance, (gx, _, gz), *_ = result["values"]
            self.assertAlmostEqual(gx, x + distance * math.cos(angle + yaw))
            self.assertAlmostEqual(gz, z + distance * math.sin(angle + yaw))

    def test_stop_before_stereo_blind_zone_and_resume_only_with_clearance(self):
        pilot = program("pilot.py")
        # Replay a closing obstacle, jitter, a dropped image and a clear lane.
        outputs = []
        for i, (distance, age) in enumerate(((2., .1), (1.2, .1), (.85, .1), (.72, .1),
                                             (.80, .1), (2., .5), (.81, .1), (1.2, .1))):
            out = pilot.evaluate(dict(inputs=[0., .48, age, distance], ns=2_000_000_000 + i * 16_666_667))
            outputs.append(out["values"][0])
        self.assertGreater(outputs[1], outputs[2])
        self.assertGreater(outputs[2], 0.)
        self.assertEqual(outputs[3:7], [0.] * 4)
        self.assertGreater(outputs[7], 0.)

    def test_camera_loss_stops_stick_without_disabling_balance(self):
        pilot = program("pilot.py")
        pilot.evaluate(dict(inputs=[.1, .5, 0., 3.], ns=1_400_000_000))
        for i, age in enumerate((.1, .41, -1., .1)):
            out = pilot.evaluate(dict(inputs=[.1, .5, age, 3.], ns=1_416_666_667 + i * 16_666_667))
            self.assertEqual(out["values"] == [0., 0.], age != .1)
        balance = program("balance.py")
        inputs = [0., 0., .04, 0., 0., 0.]
        balance.evaluate(dict(ns=0, inputs=inputs))
        left, right = balance.evaluate(dict(ns=16_666_667, inputs=inputs))["values"]
        self.assertAlmostEqual(left, right)
        self.assertAlmostEqual(left, .04 * 25.0713031)

    @unittest.skipUnless(importlib.util.find_spec("cv2") and importlib.util.find_spec("numpy"),
                         "Stereo needs OpenCV and NumPy")
    def test_stereo_integrates_each_exposure_once(self):
        import numpy as np
        env = runpy.run_path(str(GRAPH / "pose.py"))
        state = env["Estimate"]()
        disparity = np.full((256, 512), 240, dtype=np.int16)
        change = env["motion"]["Motion"](.9, np.eye(3), np.array([.04, 0., 0.]), 120)
        for t in (1., 1., .9, 1.5):
            state.observe(t, disparity, 333., .1, change)
        pose = state.sample(1.5)
        self.assertAlmostEqual(pose.x_m, .04)
        self.assertAlmostEqual(pose.age_s, .5)
        self.assertEqual(pose.inliers, 0)

    @unittest.skipUnless(importlib.util.find_spec("cv2") and importlib.util.find_spec("numpy"),
                         "Stereo needs OpenCV and NumPy")
    def test_revisit_requires_visual_agreement(self):
        import numpy as np
        env = runpy.run_path(str(GRAPH / "pose.py"))
        odom = env["Odometry"]()
        odom.pose.inliers = 80
        image = np.zeros((256, 512), dtype=np.uint8)
        disp = np.zeros(image.shape, dtype=np.int16)
        odom.revisit(1., image, disp, 333., .1)
        odom.pose.position[0] = .10
        with patch.dict(env["motion"], {"estimate": lambda *args: None}):
            odom.revisit(11., image, disp, 333., .1)
        self.assertEqual(odom.pose.revisits, 0)
        for t, inliers, x in [(12., 8, .02), (13., 80, 2.), (14., 80, .02)]:
            match = np.eye(3), np.array([x, 0., 0.]), inliers
            with patch.dict(env["motion"], {"estimate": lambda *args: match}):
                odom.revisit(t, image, disp, 333., .1)
        self.assertEqual(odom.pose.revisits, 1)
        self.assertAlmostEqual(odom.pose.position[0], .10 + .28 * (.02 - .10))
