"""Replay fixed sensor streams through both Sprint graphs and compare Python with the native C ABI."""
import math
import os
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

from test_bindings import LIB, ROOT
from kinetica._sprint import AxleObserver, BalanceControl, StereoPilot

SCENES = Path(ROOT) / "examples/scenes"
GRAPHS = [SCENES / "two_wheels_stereo_sprint.kscene.graph",
          SCENES / "depz/depz_two_wheels_stereo_sprint.kscene.graph"]


def load(folder, name, native, mode="trained"):
    with patch.dict(os.environ, KE_SPRINT_PYTHON="0" if native else "1", KE_STEERING_PYTHON="0",
                    KE_STEREO_CNN_DROP="0"):
        return runpy.run_path(str(folder / (name + ".py")), init_globals={
            "KINETICA_LIBRARY": str(LIB), "KINETICA_WEIGHT_MODE": mode})


def samples():
    for i in range(2500):
        dt = (.01, 1/60, .013, .02)[i % 4]
        if i in (500, 1101, 1600):
            dt = {500: .101, 1101: 0., 1600: -.01}[i]
        accel = (.1, math.sin(i*.13), 9.8 if i % 17 else 15.)
        yield accel, (.1*math.cos(i*.13), 0., 0.), i*3, int(10*math.sin(i*.7)), dt


@unittest.skipUnless(LIB.is_file(), "build kinetica_c first")
class NativeControlTests(unittest.TestCase):
    def test_three_filters_and_reset(self):
        for method in ("ekf", "kalman", "complementary"):
            ref = load(GRAPHS[1], "fusion", False)["compute"]
            ref.__globals__["METHOD"] = method
            observer = AxleObserver(LIB, method)
            for i, (accel, gyro, left, right, dt) in enumerate(samples()):
                expected = ref(accel, gyro, left, right, dt=dt)
                actual = observer.step(accel, gyro, left + right, dt)
                for a, b in zip(expected, actual):
                    self.assertAlmostEqual(a, b, delta=1e-11, msg=f"{method} at {i}, {accel}, {gyro}, {dt}")
                self.assertEqual(observer.state.zero, ref.__globals__["observer"].zero)

    def test_graph_feedback(self):
        for folder in GRAPHS:
            old, new = [load(folder, "fusion", n) for n in (False, True)]
            a, b = [load(folder, "balance", n) for n in (False, True)]
            self.assertIsInstance(new["observer"], AxleObserver)
            self.assertIsInstance(b["compute_wheel_rates"], BalanceControl)
            self.assertNotIsInstance(a["compute_wheel_rates"], BalanceControl)
            for i, (accel, gyro, left, right, dt) in enumerate(samples()):
                states = [f["compute"](accel, gyro, left, right, dt=dt) for f in (old, new)]
                wheels = [ctrl["compute"](.71, .2, *s[:4], (1., .02, 0., .02), dt=dt)
                          for ctrl, s in zip((a, b), states)]
                for pair in (states, wheels):
                    self.assertEqual(pair[0]._fields, pair[1]._fields)
                    for x, y in zip(*pair):
                        self.assertAlmostEqual(x, y, delta=1e-11, msg=f"{folder}, {i}, {pair}")

    def test_bad_samples(self):
        controller = BalanceControl(LIB, 1.28, 3.3)
        self.assertEqual(controller(.1, math.nan, 0., 0., 1., 0., dt=.02), (0., 0.))
        observer = AxleObserver(LIB, "ekf")
        with self.assertRaises(OverflowError):
            observer.step((0., 0., 9.81), (0., 0., 0.), 1 << 63, .02)


@unittest.skipUnless(LIB.is_file(), "build kinetica_c first")
class NativePilotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import cv2
            import numpy as np
        except ImportError as exc:
            raise unittest.SkipTest("OpenCV and NumPy required for stereo") from exc
        cls.np = np

    def test_disparity_through_all_layers(self):
        np = self.np
        rng = np.random.default_rng(818)
        frames = [np.zeros((256, 512), np.int16),
                  np.resize(np.array([-16, 0, 8, 9, 735, 736], np.int16), (256, 512)),
                  rng.integers(-16, 750, size=(256, 512), dtype=np.int16)[:, ::-1]]
        for folder in GRAPHS:
            for mode in ("trained", "zero", "random"):
                old, new = [load(folder, "pilot", n, mode) for n in (False, True)]
                self.assertIsInstance(new["pilot"], StereoPilot)
                self.assertIsNone(old["pilot"])
                self.assertEqual(old["KINETICA_WEIGHT_ID"], new["KINETICA_WEIGHT_ID"])
                for i, frame in enumerate(frames):
                    with self.subTest(folder=folder.name, mode=mode, frame=i):
                        x, y = [node["stream"].pool(frame, 220., .055) for node in (old, new)]
                        np.testing.assert_array_equal(x[1], y[1])
                        np.testing.assert_allclose(x[0], y[0], rtol=0., atol=1e-6)
                        self.assertEqual(old["stream"].observe(x) is None, new["stream"].observe(y) is None)
                        (a, stages), (b, shown) = old["encode"](x), new["encode"](y)
                        self.assertEqual([s[0] for s in stages], [s[0] for s in shown])
                        for (_, ref), (_, value) in zip(stages, shown):
                            np.testing.assert_allclose(ref, value, rtol=0., atol=2e-5)
                        self.assertEqual(list(map(len, b)), [64, 24, 8, 2])
                        for ref, value in zip(a, b):
                            np.testing.assert_allclose(ref, value, rtol=0., atol=1e-5)

    def test_invalid_and_changed_inputs(self):
        np = self.np
        pilot = load(GRAPHS[1], "pilot", True)["pilot"]
        with self.assertRaises(ValueError):
            pilot.pool(np.ones((256, 512), np.int16), 200., 0.)
        with self.assertRaises(ValueError):
            pilot.pool(np.ones((512, 256), np.int16), 200., .1)
        with self.assertRaises(ValueError):
            pilot.forward(np.full((2, 32, 64), np.nan, np.float32))
        x = np.ones((2, 32, 64), np.float32)
        first = pilot.forward(x)[-1]
        x[0, :, :32] = 0.
        self.assertGreater(np.max(abs(first - pilot.forward(x)[-1])), 1e-4)


if __name__ == "__main__":
    unittest.main()
