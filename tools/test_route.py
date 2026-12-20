"""Check the two route pilots without Qt, torch or a running editor."""
import json
import math
import os
import runpy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1] / "examples/scenes"
OPEN = ROOT / "two_wheels_route.kscene.graph"
WALLS = ROOT / "two_wheels_corridor.kscene.graph"


def pilot(folder, mode="trained"):
    return runpy.run_path(str(folder/"pilot.py"), init_globals={"KINETICA_WEIGHT_MODE": mode})


def straight(offset, fov=360, step=1):
    # Intersections of the lidar sweep with parallel straight walls.
    rays = []
    for i in range(fov//step + (fov < 360)):
        side = -math.sin(math.radians(i*step-fov/2))
        rays.append((math.copysign(.80, side)-offset)/side if abs(side) > .01 else -1.)
    return {"sample_ns": 1, "ranges": rays, "rays_h": len(rays), "fov_h_deg": fov}


def heading(yaw):
    return (math.cos(yaw/2), 0., -math.sin(yaw/2), 0.)


class SteeringTests(unittest.TestCase):
    def setUp(self):
        self.module = runpy.run_path(str(OPEN/"steering.py"))
        self.control = self.module["Steering"](True, "course")

    def test_command_integrates_previous_interval_across_wrap(self):
        ctrl = self.control
        start = math.pi-.02
        ctrl.command(.5, .6, heading(start), 0., .05)
        current = start + .05*.6*ctrl.scale
        ctrl.command(.5, 0., heading(current), 0., .05)
        self.assertAlmostEqual(ctrl.error, 0.)
        self.assertLess(ctrl.target, 0.)
        self.assertGreater(ctrl.rate, 0.)
        self.assertLess(ctrl.rate, .6*ctrl.scale)

    def test_hold_course_after_a_disturbance(self):
        for mode in ("direct", "rate", "course"):
            for side in (-1., 1.):
                ctrl = self.module["Steering"](False, mode)
                ctrl.command(.4, 0., heading(0.), 0., 1/60)
                for _ in range(90):
                    turn = ctrl.command(.4, 0., heading(side*.12), 0., 1/60)
                if mode == "course":
                    self.assertLess(side*turn, -.01)
                else:
                    self.assertAlmostEqual(turn, 0., places=6)

    def test_stall_cannot_wind_up_or_defeat_stop(self):
        for _ in range(400):
            turn = self.control.command(.4, 1., heading(0.), 0., 1/60)
            self.assertLessEqual(abs(turn), 1.)
        self.assertAlmostEqual(self.control.error, self.module["MAX_ERROR"])
        for args in ((0., 0., heading(0.), 0., 1/60),
                     (.3, 1., heading(.2), .9, 1/60),
                     (.3, 1., heading(.2), 0., .5),
                     (.3, 1., (0.,)*4, 0., 1/60)):
            self.assertEqual(self.control.command(*args), 0.)
            self.assertIsNone(self.control.target)
            self.assertEqual(self.control.command(.3, 0., heading(1.), 0., 1/60), 0.)

    def test_both_nodes_preserve_balance_priority(self):
        for folder in (OPEN, WALLS):
            run = runpy.run_path(str(folder/"balance.py"))["compute"]
            first = run(.5, .7, 0., 0., 0., 0., heading(0.), dt=1/60)
            self.assertLess(first.left_speed, first.right_speed)
            limited = run(.5, .7, .45, 0., 0., 0., heading(0.), dt=1/60)
            self.assertEqual(limited, (6., 6.))
            self.assertEqual(run(.5, .7, .9, 0., 0., 0., heading(0.), dt=1/60), (0., 0.))


class RouteTests(unittest.TestCase):
    def masked(self, **fault):
        module = runpy.run_path(str(Path(__file__).with_name("route_scan_fault.py")))
        with patch.dict(os.environ, KE_ROUTE_SCAN_FAULT=json.dumps(dict(seed=700, **fault))):
            return module["mask_scans"](lambda scan, *args, **kwargs: scan)

    def test_ray_drop_keeps_indices_and_reuses_sample(self):
        scan = straight(0., 270, 3)
        scan["ranges"] = [float(i) for i in range(91)]
        run = self.masked(loss=.5)
        masked = run(scan, heading(0.), 0., dt=1/60)
        self.assertEqual(masked, run(scan, heading(0.), 0., dt=1/60))
        self.assertEqual(masked["rays_h"], len(masked["ranges"]))
        self.assertEqual(masked["fov_h_deg"], 270)
        self.assertEqual(scan["ranges"], list(range(91)))
        self.assertTrue(all(value in (-1., index) for index, value in enumerate(masked["ranges"])))
        self.assertTrue(0 < masked["ranges"].count(-1.) < 91)
        scan["sample_ns"] += 1
        self.assertNotEqual(masked["ranges"], run(scan, heading(0.), 0., dt=1/60)["ranges"])

    def test_visible_slots_retain_the_original_azimuth(self):
        scan = straight(0., 180, 3)
        scan["ranges"] = [1.]*61
        for fault, expected in [
            ({"sector_deg": 90}, range(15, 46)),
            ({"sector_deg": 120, "centre_deg": -30}, range(41)),
            ({"sector_deg": 120, "centre_deg": 30}, range(20, 61)),
            ({"stride": 2}, range(0, 61, 2)),
            ({"stride": 4}, range(2, 59, 4)),
            ({"stride": 3, "sector_deg": 126}, range(9, 52, 3)),
            ({"stride": 10}, range(0, 61, 10)),
        ]:
            with self.subTest(fault=fault):
                masked = self.masked(**fault)(scan, heading(0.), 0., dt=1/60)
                self.assertEqual([i for i, r in enumerate(masked["ranges"]) if r > 0], list(expected))
                self.assertEqual(masked["rays_h"], 61)
                self.assertEqual(masked["fov_h_deg"], 180)
                self.assertEqual(scan["ranges"], [1.]*61)

    def test_range_noise_repeats_and_keeps_invalid_returns(self):
        scan = straight(0., 180, 3)
        def run():
            return self.masked(sigma_m=.05)(scan, heading(0.), 0., dt=1/60)["ranges"]
        first = run()
        self.assertEqual(first, run())
        self.assertNotEqual(first[0], scan["ranges"][0])
        self.assertEqual(first[30], -1.)
        self.assertEqual(self.masked()(scan, heading(0.), 0., dt=1/60), scan)

    def test_invalid_visibility_settings(self):
        for fault in ({"stride": 0}, {"stride": 1.5}, {"sigma_m": -1},
                      {"sector_deg": 361}, {"centre_deg": 181}, {"loss": math.nan}):
            with self.subTest(fault=fault), self.assertRaises(ValueError):
                self.masked(**fault)

    def test_blackout_is_timed_by_sensor(self):
        mask = self.masked(blackout_s=.5)
        scan = straight(0.)
        for stamp, blind in ((7999999999, False), (8000000000, True), (8499999999, True), (8500000000, False)):
            scan["sample_ns"] = stamp
            masked = mask(scan, heading(0.), 0., dt=1/60)
            self.assertEqual(masked["sample_ns"], stamp)
            self.assertEqual(masked["ranges"], [-1.]*360 if blind else scan["ranges"])

    def test_complete_loss_cannot_start_a_lap(self):
        mask = self.masked(loss=1.)
        scan = mask(straight(.2), heading(0.), 0., dt=1/60)
        self.assertEqual(pilot(WALLS)["compute"](scan, heading(0.), 0., dt=1/60), (0., 0.))

    def test_projection_preserves_side_and_tangent(self):
        curve = runpy.run_path(str(OPEN/"route.py"))
        for i in range(65):
            x, z, ux, uz, k, _ = curve["sample"](math.tau*i/64)
            for offset in (-.60, .45):
                d, a, b, actual, _ = curve["project"](x-offset*uz, z+offset*ux)
                self.assertAlmostEqual(d, offset, places=6)
                self.assertAlmostEqual(ux*a+uz*b, 1., places=6)
                self.assertAlmostEqual(k, actual, places=6)

    def test_steer_back_from_either_side(self):
        node = pilot(WALLS)
        for offset in (-.22, .22):
            scan = straight(offset)
            d, a, k = node["lane"](scan["ranges"], 0., 0.)
            self.assertAlmostEqual(d, offset)
            self.assertAlmostEqual(a, 0.)
            self.assertAlmostEqual(k, 0.)
            stick = pilot(WALLS)["compute"](scan, (1., 0., 0., 0.), .3, dt=1/60)
            self.assertLess(stick.turn*offset, 0.)

    def test_stale_lidar_cannot_drive(self):
        run = pilot(WALLS)["compute"]
        scan = straight(0.)
        args = (scan, (1., 0., 0., 0.), .3)
        self.assertGreater(run(*args, dt=1/60).throttle, 0.)
        for _ in range(32):
            last = run(*args, dt=1/60)
        self.assertEqual(last, (0., 0.))

    def test_sector_includes_both_edges(self):
        for fov, step in ((270, 3), (180, 2), (210, 5)):
            node = pilot(WALLS)
            scan = straight(-.14, fov, step)
            self.assertEqual(len(scan["ranges"]), fov//step+1)
            d, a, k = node["lane"](scan["ranges"], 0., 0., fov)
            self.assertAlmostEqual(d, -.14)
            self.assertAlmostEqual(a, 0.)
            self.assertAlmostEqual(k, 0.)
            self.assertGreater(node["compute"](scan, (1., 0., 0., 0.), .3, dt=1/60).turn, 0.)

    def test_insufficient_wall_evidence(self):
        for scan in (straight(0., 60, 1), straight(0., 180, 15)):
            self.assertEqual(pilot(WALLS)["compute"](scan, (1., 0., 0., 0.), .3, dt=1/60), (0., 0.))

    def test_shared_weights_and_no_bypass(self):
        for mode in ("zero", "random", "trained"):
            road, corridor = pilot(OPEN, mode), pilot(WALLS, mode)
            self.assertEqual(road["KINETICA_WEIGHT_ID"], corridor["KINETICA_WEIGHT_ID"])
            if mode == "zero":
                q = (1., 0., 0., 0.)
                self.assertEqual(road["compute"](0., -3., q, .2, 0., dt=1/60), (0., 0.))
                self.assertEqual(corridor["compute"](straight(.20), q, .2, dt=1/60), (0., 0.))

    def test_candidate_is_isolated_and_finite(self):
        deployed = pilot(OPEN)["KINETICA_WEIGHT_ID"]
        with tempfile.TemporaryDirectory() as folder:
            candidate = Path(folder)/"candidate.json"
            data = json.loads((OPEN/"model.json").read_text())
            data["layers"][0][0][0][0] = .12345
            candidate.write_text(json.dumps(data))
            with patch.dict(os.environ, KE_ROUTE_MODEL=str(candidate)):
                self.assertNotEqual(deployed, pilot(WALLS)["KINETICA_WEIGHT_ID"])
                data["layers"][0][0][0][0] = math.nan
                candidate.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    pilot(OPEN)
                self.assertEqual(pilot(OPEN,"zero")["KINETICA_WEIGHT_ID"], pilot(WALLS,"zero")["KINETICA_WEIGHT_ID"])
        self.assertEqual(deployed, pilot(OPEN)["KINETICA_WEIGHT_ID"])

    def test_wiring(self):
        for folder in (OPEN, WALLS):
            graph = json.loads(Path(str(folder)+".json").read_text(encoding="utf-8"))
            wires = graph["wires"]
            self.assertEqual({(w["from"], w["out"], w["in"]) for w in wires
                              if w["to"] == 4 and w["in"] < 2}, {(17, 0, 0), (17, 1, 1)})
            self.assertEqual([(w["from"], w["out"]) for w in wires
                              if w["to"] == 4 and w["in"] == 6], [(1, 3)])
            balance = next(n for n in graph["nodes"] if n["id"] == 4)
            worker = runpy.run_path(str(ROOT.parents[1]/"clients/python/kinetica/node_worker.py"))
            spec = worker["signature"]((folder/"balance.py").read_text())
            for key, name in (("inputs","names"), ("channels","channels"), ("outputs","outputs"), ("returns","returns")):
                self.assertEqual(balance[key], spec[name])
            nodes = {n["id"] for n in graph["nodes"]}
            self.assertEqual(14 in nodes, folder == OPEN)
            self.assertEqual(23 in nodes, folder == WALLS)
            self.assertEqual(26 in nodes, folder == OPEN)


if __name__ == "__main__":
    unittest.main()
