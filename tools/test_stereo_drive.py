"""Check the stereo source, loss of depth, and the network shown in the Perceptron inspector."""
import json
import runpy
import unittest
from pathlib import Path
from unittest.mock import Mock

try:
    import cv2
    import numpy as np
except ImportError as exc:
    raise unittest.SkipTest("Stereo pilot tests require OpenCV and NumPy") from exc


GRAPH = Path(__file__).resolve().parents[1] / "examples/scenes/two_wheels_stereo.kscene.graph"
LEVEL = (1., 0., 0., 0.)


def controller(mode="trained"):
    return runpy.run_path(str(GRAPH/"pilot.py"), init_globals={"KINETICA_WEIGHT_MODE": mode})["compute"]


class StereoDriveTests(unittest.TestCase):
    def test_stereo_sensor_drives_the_typed_input(self):
        scene = GRAPH.with_suffix("").read_text(encoding="utf-8")
        self.assertNotIn("\n  lidar ", scene)
        graph = json.loads(Path(str(GRAPH)+".json").read_text(encoding="utf-8"))
        nodes = {n["id"]: n for n in graph["nodes"]}
        sensor, = (n for n in nodes.values() if n["type"] == "stereo")
        self.assertIn(f'object id {sensor["object"]} visible 1 locked 0 parent 2\n  pose', scene)
        link, = (w for w in graph["wires"] if w["from"] == sensor["id"])
        target = nodes[link["to"]]
        self.assertEqual(target["file"], "camera.py")
        self.assertEqual(target["channels"][link["in"]], "camera")
        self.assertTrue(sensor["depth_preview"])

    def test_blank_stereo_and_mirrored_openings(self):
        opening = runpy.run_path(str(GRAPH/"camera.py"))["opening"]
        blank = np.zeros((256, 512), np.uint8)
        disparity = cv2.StereoSGBM_create(0, 48, 5).compute(blank, blank)
        self.assertEqual(opening(disparity, 130., .1, 0.), (0., 0.))
        for sign in (-1, 1):
            disparity.fill(36*16)
            start = 172 + sign*68
            disparity[:, start:start+184] = 8*16
            aim, quality = opening(disparity, 130., .1, 0.)
            self.assertGreater(quality, .35)
            self.assertGreater(aim*sign, .2)
            self.assertGreater(controller()(aim, quality, .05, LEVEL, .5, dt=.02).turn*sign, .1)

    def test_expiry_and_rebinding_require_fresh_frames(self):
        camera = runpy.run_path(str(GRAPH/"camera.py"))["compute"]
        state = camera.__globals__
        state["worker"] = Mock()
        state["worker"].is_alive.return_value = True
        pilot = controller()

        def tick(device=24):
            view = camera(LEVEL, {"sensor": device}, dt=.02)
            return pilot(*view, LEVEL, .4, dt=.02)

        self.assertEqual(tick(), (0., 0.))
        state["latest"] = (1, .2, .9, 0.)
        self.assertGreater(tick().throttle, .1)
        for _ in range(16):
            result = tick()
        self.assertEqual(result, (0., 0.))
        state["latest"] = (1, .2, .9, .34)
        self.assertGreater(tick().throttle, .1)
        self.assertEqual(tick(36), (0., 0.))
        state["latest"] = (2, -.2, .9, 0.)
        self.assertLess(tick(36).turn, 0.)

    def test_live_activations_are_the_commands(self):
        for mode in ("trained", "zero", "random"):
            pilot = controller(mode)
            stick = pilot(.3, .9, .05, LEVEL, .5, dt=.02)
            layers = pilot.__globals__["kinetica_frame"]["layers"]
            self.assertEqual(tuple(map(len, layers)), (4, 12, 8, 2))
            self.assertEqual(tuple(layers[-1]), stick)
            if mode == "zero":
                self.assertEqual(stick, (0., 0.))
            self.assertEqual(pilot(.3, 0., .01, LEVEL, .5, dt=.02), (0., 0.))
            self.assertIsNone(pilot.__globals__["kinetica_frame"])
