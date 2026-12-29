"""Check the Husky RTK observer using only time-stamped sensor packets and planar odometry."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import unittest


FILE = Path(__file__).resolve().parents[1] / "examples/plugins/car_path_follow/rtk.py"
SPEC = importlib.util.spec_from_file_location("car_rtk", FILE)
rtk = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(rtk)


def packet(ms, x=0., z=0., vx=0., vz=0.):
    return dict(position=[x, 0.6, z], velocity=[vx, 0., vz], sample_ns=ms * 1_000_000)


class RtkTests(unittest.TestCase):
    def setUp(self):
        self.car = SimpleNamespace(x=0., z=0., yaw=0.)
        self.nav = rtk.RtkOdometry(70, (0., 0.))

    def test_antenna_lever_and_timestamp_are_compensated(self):
        self.car.yaw = math.pi / 2
        self.nav = rtk.RtkOdometry(70, (.2, .1))
        self.nav.update(self.car, packet(100, .1, -.2, .25, -.4), 200_000_000)
        self.assertAlmostEqual(self.car.x, .025)
        self.assertAlmostEqual(self.car.z, -.04)

    def test_a_held_reading_does_not_cancel_motion(self):
        self.nav.update(self.car, packet(200), 200_000_000)
        self.car.x = .04
        for ms in (200, 180, 200):
            self.nav.update(self.car, packet(ms), 250_000_000)
        self.assertEqual(self.car.x, .04)
        self.assertTrue(self.nav.fresh(450_000_000))
        self.assertFalse(self.nav.fresh(501_000_000))

    def test_missing_old_future_invalid_and_unfixed_packets_are_ignored(self):
        for p in ({}, packet(1), packet(1100), dict(packet(990), problem="no fix"),
                  dict(packet(990), position=None), dict(packet(990), velocity=[0.]),
                  packet(990, math.nan), packet(990, vz=math.inf), packet(990, None)):
            self.nav.update(self.car, p, 1_000_000_000)
            self.assertIsNone(self.nav.stamp)
            self.assertEqual((self.car.x, self.car.z), (0., 0.))

    def test_first_fix_and_recovery_cannot_jump_or_infer_slip(self):
        self.nav.update(self.car, packet(100, 3., 4.), 100_000_000)
        self.assertAlmostEqual(math.hypot(self.car.x, self.car.z), .08)
        self.assertTrue(self.nav.clipped)
        self.nav.update(self.car, packet(240, .04, .05), 240_000_000)
        self.assertEqual(self.nav.lateral, 0.)
        self.nav.update(self.car, packet(380, .04, .04), 380_000_000)
        self.assertGreater(self.nav.lateral, 0.)
        self.nav.update(self.car, packet(2000, .04, .06), 2_000_000_000)
        self.assertEqual(self.nav.lateral, 0.)

    def test_slip_is_relative_to_chassis_heading(self):
        for angle in (0., math.pi / 2, math.pi, -math.pi / 2):
            car = SimpleNamespace(x=0., z=0., yaw=angle)
            nav = rtk.RtkOdometry(70, (0., 0.))
            nav.update(car, packet(100), 100_000_000)
            nav.update(car, packet(250, -.015 * math.sin(angle), -.015 * math.cos(angle)), 250_000_000)
            self.assertAlmostEqual(nav.lateral, .1 * (1 - math.exp(-.15 / .60)))


if __name__ == "__main__":
    unittest.main()
