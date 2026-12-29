"""Check scan registration and destination reporting without simulator pose feedback."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import unittest


FILE = Path(__file__).resolve().parents[1] / "examples/plugins/car_path_follow/navigation.py"
SPEC = importlib.util.spec_from_file_location("car_navigation", FILE)
nav = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(nav)


def room_scan(x=0.0, z=0.0, yaw=0.0, corridor=False):
    """Ray distances to two or four vertical walls, plus the floor, from a chassis-mounted lidar."""
    ranges = []
    for ring in range(16):
        el = math.radians(-15 + 2 * ring)
        for i in range(240):
            a = yaw - math.pi + i * math.tau / 240
            sx, sz = math.cos(a) * math.cos(el), -math.sin(a) * math.cos(el)
            d = (math.copysign(2.0, sz) - z) / sz if abs(sz) > 1e-8 else math.inf
            if not corridor and abs(sx) > 1e-8:
                d = min(d, (math.copysign(3.0, sx) - x) / sx)
            if el < 0:
                d = min(d, -0.6 / math.sin(el))
            ranges.append(d if d < 12 else -1.0)
    return ranges


class ScanTests(unittest.TestCase):
    def setUp(self):
        self.odometry = nav.ScanOdometry((0, 0), math.tau, 16, math.radians(30))

    def test_translation_from_oblique_view_reduces_encoder_drift(self):
        self.assertEqual(self.odometry.update(room_scan(), 0.6, (0, 0, 0)), (0, 0))
        actual = (0.28, 0.12)
        estimate = (0.33, 0.09)
        yaw = 0.34
        for _ in range(5):
            dx, dz = self.odometry.update(room_scan(*actual, yaw), 0.6, (*estimate, yaw))
            estimate = estimate[0] + dx, estimate[1] + dz
        self.assertLess(math.dist(actual, estimate), 0.01)

    def test_parallel_walls_and_missing_scans_do_not_move_the_car(self):
        scan = room_scan(corridor=True)
        self.odometry.update(scan, 0.6, (0, 0, 0))
        for ranges in (scan, [], [-1.0] * len(scan), scan[1:]):
            self.assertEqual(self.odometry.update(ranges, 0.6, (0.03, 0.02, 0)), (0, 0))
        flat = nav.ScanOdometry((0, 0), math.tau, 1, 0)
        self.assertEqual(flat.update(scan[:240], 0.6, (0, 0, 0)), (0, 0))

    def test_dropped_scans_do_not_pull_back_to_old_reference(self):
        scan = room_scan()
        self.odometry.update(scan, 0.6, (0, 0, 0))
        self.assertEqual(self.odometry.update(scan, 0.6, (2, 0, 0)), (0, 0))
        self.assertEqual(self.odometry.reference[1], (2, 0))

    def test_scan_used_once_even_if_packets_arrive_out_of_order(self):
        car = SimpleNamespace(x=0, z=0, yaw=0)
        pilot = nav.Navigator(7, (0, 0), math.tau, 16, math.radians(30))
        scan = room_scan()
        for stamp in (1, 2):
            pilot.observe(car, {7: {"sample_ns": stamp, "ranges": scan}})
        car.x = 0.05
        pilot.observe(car, {7: {"sample_ns": 3, "ranges": scan}})
        updated = car.x
        self.assertLess(updated, 0.05)
        for stamp in (3, 2, -1):
            pilot.observe(car, {7: {"sample_ns": stamp, "ranges": scan}})
        self.assertEqual(car.x, updated)

    def test_arrival_uses_destination_and_requires_low_speed(self):
        car = SimpleNamespace(x=0, z=0, speed=0)
        pilot = nav.Navigator(7, (0, 0), math.tau)
        goal = (5.0, 0.5, 0)
        target = pilot.carrot_for(car, goal, 1 / 60)
        self.assertLess(target["position"][0], 0.01)
        self.assertEqual(pilot.progress(car), 5)
        car.x, car.speed = 4.92, 0.3
        pilot.progress(car)
        self.assertNotEqual(pilot.state, "У цели")
        car.speed = 0.0
        self.assertAlmostEqual(pilot.progress(car), 0.08)
        self.assertEqual(pilot.state, "У цели")
        car.x = 4.8
        pilot.progress(car)
        self.assertNotEqual(pilot.state, "У цели")

    def test_hold_ignores_position_noise_and_restarts_from_here(self):
        car = SimpleNamespace(x=0, z=0)
        pilot = nav.Navigator(7, (0, 0), math.tau)
        goal = (1, 0.4, 0)
        self.assertIsNotNone(pilot.carrot_for(car, goal, 1/60))
        car.x = .97
        self.assertIsNone(pilot.carrot_for(car, goal, 1/60))
        car.x = .93
        self.assertIsNone(pilot.carrot_for(car, goal, 1/60))
        new = pilot.carrot_for(car, (1, .4, 2), 1/60)
        self.assertLess(math.dist(new["position"][::2], (car.x, car.z)), .01)
        self.assertGreater(new["position"][2], 0)

    def test_blocked_new_goal_drops_old_route(self):
        car = SimpleNamespace(x=0, z=0)
        pilot = nav.Navigator(7, (0, 0), math.tau)
        self.assertIsNotNone(pilot.carrot_for(car, (3, .4, 0), 1/60))
        pilot.costmap.blocked.add(pilot.costmap.cell(1, 1))
        self.assertIsNone(pilot.carrot_for(car, (1, .4, 1), 1/60))
        self.assertIsNone(pilot.path)


if __name__ == "__main__":
    unittest.main()
