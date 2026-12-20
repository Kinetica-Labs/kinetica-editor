"""Compare the native Sprint heading loop, its internal memory and the resulting LQR wheel commands."""
import math
import os
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

from test_bindings import LIB, ROOT
from kinetica.steering import HeadingControl


SCENES = Path(ROOT) / "examples/scenes"
SPRINT = SCENES / "depz/depz_two_wheels_stereo_sprint.kscene.graph"
REFERENCE = runpy.run_path(str(SPRINT / "steering.py"))["Steering"]


def sequence():
    """Cross +pi repeatedly, negate equivalent quaternions, stall, fall, lose samples and restart."""
    for i in range(2000):
        dt = (1/60, 1/100, .047, .1)[i % 4]
        yaw = math.pi - .024 + i*.01 + 1.4*math.sin(i*.02)
        sign = -1 if i % 2 else 1
        q = (sign*math.cos(yaw/2), sign*.02, -sign*math.sin(yaw/2), -sign*.022)
        throttle, turn, pitch = .5*math.cos(i*.008), 1.15*math.sin(i*.012), .06*math.cos(i*.019)
        if i % 257 == 0:
            dt = 0.
        if i % 163 == 0:
            pitch = .851
        if i % 121 == 0:
            throttle = turn = 0.
        if i % 137 == 0:
            q = (0., 0., 0., 0.)
        yield throttle, turn, q, pitch, dt


@unittest.skipUnless(LIB.is_file(), "build the kinetica_c shared library first")
class NativeHeadingTests(unittest.TestCase):
    def test_same_rotation_for_both_quaternion_signs(self):
        a, b = (HeadingControl(LIB, "course", 1.08) for _ in range(2))
        for throttle, turn, q, pitch, dt in sequence():
            self.assertEqual(a.command(throttle, turn, q, pitch, dt),
                             b.command(throttle, turn, tuple(-x for x in q), pitch, dt))

    def test_step_and_memory(self):
        for mode in ("direct", "rate", "course"):
            for corridor in (False, True):
                with self.subTest(mode=mode, corridor=corridor):
                    ref = REFERENCE(corridor, mode)
                    native = HeadingControl(LIB, mode, ref.scale)
                    for i, inputs in enumerate(sequence()):
                        old, new = ref.command(*inputs), native.command(*inputs)
                        context = f"tick {i}, inputs {inputs}"
                        self.assertAlmostEqual(old, new, delta=1e-11, msg=context)
                        self.assertEqual(ref.previous is not None, bool(native.state.ready), context)
                        for key in ("previous", "target", "request", "rate", "error"):
                            expected = getattr(ref, key)
                            self.assertAlmostEqual(0. if expected is None else expected, getattr(native.state, key),
                                                   delta=1e-11, msg=f"{key}, {context}")

    def test_both_sprint_graphs_drive_the_same_wheels(self):
        for folder in (SPRINT, SCENES / "two_wheels_stereo_sprint.kscene.graph"):
            for mode in ("direct", "rate", "course"):
                with self.subTest(scene=folder.name, mode=mode), patch.dict(os.environ, KE_ROUTE_YAW=mode):
                    path = str(folder / "balance.py")
                    with patch.dict(os.environ, KE_SPRINT_PYTHON="1"):
                        old = runpy.run_path(path, init_globals={"KINETICA_LIBRARY": str(LIB)})
                    with patch.dict(os.environ, KE_SPRINT_PYTHON="0", KE_STEERING_PYTHON="0"):
                        new = runpy.run_path(path, init_globals={"KINETICA_LIBRARY": str(LIB)})
                    self.assertNotIsInstance(old["steering"], HeadingControl)
                    self.assertIsInstance(new["steering"], HeadingControl)
                    for i, (throttle, turn, q, pitch, dt) in enumerate(sequence()):
                        args = (throttle, turn, pitch, .24*math.sin(i*.017), .9*math.cos(i*.01), -.8*math.sin(i*.01), q)
                        a, b = old["compute"](*args, dt=dt), new["compute"](*args, dt=dt)
                        for left, right in zip(a, b):
                            self.assertAlmostEqual(left, right, delta=1e-11, msg=f"wheels at {i}, {args}, dt={dt}")

    def test_invalid_sample_resets_without_steering(self):
        ctrl = HeadingControl(LIB, "course", 1.08)
        level = (1., 0., 0., 0.)
        for invalid in ((math.nan, .4, level, 0, .02), (.5, math.inf, level, 0, .02),
                        (.5, .4, (math.nan, 0, 0, 0), 0, .02), (.5, .4, level, math.inf, .02),
                        (.5, .4, level, 0, math.nan), (.5, .4, level, 0, .10001)):
            self.assertGreater(ctrl.command(.7, .4, level, .85, .1), 0)
            self.assertEqual(ctrl.command(*invalid), 0.)
            self.assertFalse(ctrl.state.ready)
            self.assertEqual(ctrl.state.rate, 0.)
        ctrl.command(.7, .4, level, 0, .05)
        ctrl.reset()
        self.assertFalse(ctrl.state.ready)


if __name__ == "__main__":
    unittest.main()
