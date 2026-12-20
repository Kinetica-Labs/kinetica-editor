"""Check the stereo-only Nav2 example without requiring a ROS installation."""
import json
import math
import runpy
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1] / "examples/ros2/stereo_nav2"
SCENE = runpy.run_path(str(ROOT / "scene.py"))


class StereoNav2Tests(unittest.TestCase):
    def test_moving_cube_with_surveyed_map(self):
        for brain in (False, True):
            with self.subTest(brain=brain), TemporaryDirectory() as folder:
                scene = SCENE["prepare"](Path(folder), "/tmp/test-endpoint", (4., .45, 0.),
                                         arena=True, mapped=True, brain=brain, interactive=True)
                graph = json.loads(Path(str(scene)+".graph.json").read_text())
                self.assertIn("object id 780 visible 1 locked 0", scene.read_text())
                self.assertIn("goal effector 2", scene.read_text())
                nodes = {n["id"]: n for n in graph["nodes"]}
                self.assertEqual(nodes[16]["object"], 780)
                self.assertEqual(nodes[23]["inputs"][5], "goal")
                self.assertIn({"from": 16, "out": 0, "to": 23, "in": 5}, graph["wires"])
                bridge = runpy.run_path(str(Path(str(scene)+".graph")/"adapter.py"))["compute"]
                link = Mock()
                link.recv.side_effect = BlockingIOError
                bridge.__globals__["link"] = link
                for point in ([4., 1.35, -4.], [6.85, 1.35, -2.97]):
                    bridge({"sensor": 24}, (1., 0., 0., 0.), 0., 0., 0., point, dt=.01)
                    self.assertEqual(json.loads(link.send.call_args.args[0])[-1], point)

    def test_route_pilot_owns_both_stick_channels(self):
        with TemporaryDirectory() as folder:
            scene = SCENE["prepare"](Path(folder), "/tmp/test-endpoint", (4., .45, 0.),
                                     arena=True, mapped=True, brain=True)
            graph = json.loads(Path(str(scene)+".graph.json").read_text())
            code = Path(str(scene)+".graph")
            nodes = {n["id"]: n for n in graph["nodes"]}
            self.assertNotIn(16, nodes)
            self.assertNotIn("position", nodes[23]["channels"])
            self.assertEqual(nodes[23]["returns"], nodes[17]["channels"])
            self.assertEqual(nodes[23]["outputs"], nodes[17]["inputs"])
            self.assertEqual([(w["from"], w["out"], w["in"]) for w in graph["wires"] if w["to"] == 17],
                             [(23, i, i) for i in range(8)])
            self.assertEqual([(w["from"], w["out"], w["in"]) for w in graph["wires"]
                              if w["to"] == 4 and w["in"] < 2], [(17, 0, 0), (17, 1, 1)])
            bridge = runpy.run_path(str(code/"adapter.py"))["compute"]
            link = Mock()
            link.recv.side_effect = [b'[0.01, 0, 0.3, 0, 0, 0, 0, 0.5, 1, {}]', BlockingIOError()]
            bridge.__globals__["link"] = link
            sample = ({"sensor": 24}, (1., 0., 0., 0.), 0., 0., 0.)
            signals = bridge(*sample, dt=.01)
            self.assertEqual(list(signals._fields), nodes[17]["inputs"])
            self.assertIsNone(json.loads(link.send.call_args.args[0])[-1])
            pilot = runpy.run_path(str(code/"pilot.py"))["compute"]
            command = pilot(*signals, dt=.01)
            self.assertGreater(command.throttle, 0.)
            self.assertLessEqual(command.throttle, .5/1.28)
            self.assertLess(command.turn, 0.)
            frame = pilot.__globals__["kinetica_frame"]
            self.assertEqual(list(map(len, frame["layers"])), [7, 24, 16, 2])
            self.assertAlmostEqual(frame["layers"][0][1], math.sin(.3))
            pivot = pilot(*signals._replace(limit_mps=0.), dt=.01)
            self.assertEqual(pivot.throttle, 0.)
            self.assertEqual(pivot.turn, command.turn)
            zero = runpy.run_path(str(code/"pilot.py"), init_globals={"KINETICA_WEIGHT_MODE": "zero"})
            self.assertEqual(zero["compute"](*signals, dt=.01), (0., 0.))
            link.recv.side_effect = BlockingIOError
            for _ in range(4):
                stale = bridge(*sample, dt=.1)
            self.assertEqual(stale.limit_mps, 0.)
            for _ in range(2):
                self.assertEqual(pilot(*stale, dt=.01), (0., 0.))
                stopped = pilot.__globals__.pop("kinetica_frame")
                self.assertTrue(stopped["label"].startswith("Стоп"))
                self.assertEqual(stopped["layers"], frame["layers"])
            self.assertEqual(pilot(*signals._replace(offset=math.nan), dt=.01), (0., 0.))

    def test_checkpoint_is_not_a_position_sensor(self):
        with TemporaryDirectory() as folder:
            scene = SCENE["prepare"](Path(folder), "/tmp/test-endpoint", (4., .45, 0.), arena=True, mapped=True)
            graph = json.loads(Path(str(scene)+".graph.json").read_text())
            self.assertNotIn("Куб-цель", scene.read_text())
            self.assertNotIn(16, [n["id"] for n in graph["nodes"]])
            bridge = next(n for n in graph["nodes"] if n["id"] == 23)
            self.assertNotIn("position", bridge["channels"])
            self.assertEqual(len(bridge["inputs"]), 5)
            adapter = runpy.run_path(str(Path(str(scene)+".graph")/bridge["file"]))
            compute = adapter["compute"]
            link = Mock()
            link.recv.side_effect = BlockingIOError
            compute.__globals__["link"] = link
            compute({"sensor": 24}, (1., 0., 0., 0.), 0., 0., 0., dt=.01)
            self.assertIsNone(json.loads(link.send.call_args.args[0])[-1])

    def test_arena_uses_the_movable_goal_and_stereo_in_the_control_graph(self):
        with TemporaryDirectory() as folder:
            scene = SCENE["prepare"](Path(folder), "/tmp/test-endpoint", (4., -.65, 0.), arena=True)
            data = scene.read_text(encoding="utf-8")
            graph = json.loads(Path(str(scene)+".graph.json").read_text(encoding="utf-8"))
            code = Path(str(scene)+".graph")
            self.assertTrue((code / "adapter.py").is_file())
            self.assertFalse((code / "pilot.py").exists())
        self.assertEqual(data.count('entity "Стена '), 4)
        self.assertEqual(data.count('entity "Столб '), 5)
        self.assertNotIn("\n  lidar ", data)
        marker = data.split('entity "Куб-цель Nav2"')[1].split("\nend")[0]
        self.assertIn("object id 780 visible 1 locked 0", marker)
        self.assertNotIn("collider", marker)
        x, _, z = map(float, marker.split("position ")[1].split()[:3])
        u, v = SCENE["local"](x, z)
        self.assertAlmostEqual(u, 4.)
        self.assertAlmostEqual(v, -.65)
        nodes = {n["id"]: n for n in graph["nodes"]}
        self.assertEqual(nodes[16]["object"], 780)
        self.assertEqual(nodes[24]["type"], "stereo")
        self.assertEqual(nodes[23]["file"], "adapter.py")
        wires = {(w["from"], w["out"], w["to"], w["in"]) for w in graph["wires"]}
        self.assertIn((16, 0, 23, nodes[23]["inputs"].index("goal")), wires)
        self.assertIn((24, 0, 23, nodes[23]["inputs"].index("camera")), wires)
        self.assertIn((23, 0, 4, 0), wires)
        self.assertIn((23, 1, 4, 1), wires)

    def test_stick_direction_and_lost_commands(self):
        adapter = runpy.run_path(str(ROOT / "adapter.py"))
        stick, compute = adapter["stick"], adapter["compute"]
        self.assertLess(stick(.25, .4).turn, 0.)
        self.assertEqual(stick(.25, math.nan), (0., 0.))
        link = Mock()
        link.recv.side_effect = [b'[0.01, 0.25, 0.4, {"selected":[[[0,0],[1,1]]]}]', BlockingIOError()]
        compute.__globals__["link"] = link
        sample = ({"sensor": 24}, (1., 0., 0., 0.), 0., 0., 0., (1., 1., 2.))
        self.assertEqual(compute(*sample, dt=.01), stick(.25, .4))
        self.assertIn("selected", compute.__globals__["kinetica_paths"])
        link.recv.side_effect = BlockingIOError
        for _ in range(4):
            result = compute(*sample, dt=.1)
        self.assertEqual(result, (0., 0.))
        self.assertIsNone(compute.__globals__["kinetica_paths"])


class StereoMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            with patch.object(sys, "path", [str(ROOT), *sys.path]):
                cls.survey = runpy.run_path(str(ROOT/"survey.py"))
                cls.tv = runpy.run_path(str(ROOT/"tv_check.py"))
            cls.map_type = runpy.run_path(str(ROOT/"survey_map.py"))["SurveyMap"]
            cls.memory_type = runpy.run_path(str(ROOT/"experience.py"))["TravelMemory"]
            cls.control = runpy.run_path(str(ROOT/"path_control.py"))
        except ImportError as exc:
            raise unittest.SkipTest("Requires NumPy and OpenCV") from exc

    def test_route_signs_curves_and_projection(self):
        route = self.control["Route"]
        line = route([(0., 0.), (0., 0.), (2., 0.)])
        offset, heading, bend, ahead = line.observe(1., .17, -.2)
        self.assertAlmostEqual(offset, -.17)
        self.assertAlmostEqual(heading, .2)
        self.assertEqual((bend, ahead), (0., 0.))
        for sign in (-1., 1.):
            arc = route([(math.sin(i/50.), sign*(1-math.cos(i/50.))) for i in range(80)])
            sample = arc.observe(math.sin(.7), sign*(1-math.cos(.7)), sign*.7)
            self.assertAlmostEqual(sample[1], 0., places=4)
            for curvature in sample[2:]:
                self.assertAlmostEqual(curvature, -sign, delta=.02)
        for bad in ([], [(1., 1.)]*2, [(0., 0.), (math.nan, 1.)]):
            with self.assertRaises(ValueError):
                route(bad)

    def test_stop_before_unknown_inflated_or_outside_map(self):
        import numpy as np
        info = SimpleNamespace(width=20, height=20, resolution=.05,
                               origin=SimpleNamespace(position=SimpleNamespace(x=-.5, y=-.5)))
        o = SimpleNamespace(x=0., y=0., yaw=0.)
        cells = np.zeros((20, 20), dtype=np.int8)
        clear = self.control["clear_ahead"]
        self.assertTrue(clear(cells, info, o, .5))
        for cost in (-1, 99, 100):
            cells[10, 15] = cost
            self.assertFalse(clear(cells, info, o, .5))
            self.assertTrue(clear(cells, info, o, .1))
            self.assertTrue(clear(cells, info, o, .5, pivot=True))
            cells[10, 10] = cost
            self.assertFalse(clear(cells, info, o, .5, pivot=True))
            cells[10, 10] = 0
        o.yaw = math.pi
        self.assertTrue(clear(cells, info, o, .5))
        self.assertFalse(clear(cells, info, o, 1.))

    def test_survey_only_clears_supported_floor(self):
        import numpy as np
        high = np.zeros(self.survey["SHAPE"], dtype=int)
        floor = high.copy()
        high[0, 0], floor[0, 0], floor[0, 1] = 5, 15, 5
        cells = self.survey["classify"]([(high, floor)])
        self.assertEqual(cells[0, :3].tolist(), [0, 254, 205])
        with TemporaryDirectory() as folder:
            self.survey["export"](Path(folder), cells)
            import cv2
            image = cv2.imread(str(Path(folder)/"arena.pgm"), 0)
            np.testing.assert_array_equal(image[-1], cells[0])

    def test_travel_costs_cannot_clear_surveyed_walls(self):
        import numpy as np
        pose = SimpleNamespace(position=SimpleNamespace(x=-.5, y=-.5),
                               orientation=SimpleNamespace(x=0., y=0., z=0.))
        info = SimpleNamespace(width=20, height=20, resolution=.05, origin=pose)
        data = np.zeros((20, 20), dtype=np.int8)
        data[2, 4], data[1, 4] = 100, -1
        msg = SimpleNamespace(info=info, data=data.ravel(), header=SimpleNamespace(frame_id="odom"))
        memory = self.memory_type()
        survey = self.map_type(msg, memory, (.1, 0.))
        costs = survey.costs(np.full_like(memory.visits, 7, dtype=np.int8))
        self.assertEqual((costs[2, 4], costs[1, 4], costs[10, 10]), (100, -1, 7))
        self.assertEqual(survey.cells[10, 10], 0)
        for point in [(-.28, -.37), (-.28, -.43), (1., 1.)]:
            with self.assertRaises(ValueError):
                self.map_type(msg, memory, point)
        pose.orientation.z = .1
        with self.assertRaises(ValueError):
            self.map_type(msg, memory, (0., 0.))

    def test_tv_leaves_large_blind_regions_unknown(self):
        import numpy as np
        valid = np.ones((30, 40), dtype=bool)
        valid[:, 12:28] = False
        valid[5, 4] = False
        data = np.where(valid, 7., np.nan)
        restored, supported = self.tv["tv"](data, valid)
        self.assertTrue(supported[5, 4])
        self.assertFalse(supported[:, 20].any())
        self.assertTrue(np.isfinite(restored).all())
        np.testing.assert_allclose(restored[supported], 7., atol=1e-4)


class StereoGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.stereo = runpy.run_path(str(ROOT / "stereo.py"))
        except ImportError as exc:
            raise unittest.SkipTest("Requires NumPy and OpenCV") from exc

    def test_moving_stereo_needs_two_consistent_frames(self):
        import numpy as np
        evidence = self.stereo["StereoEvidence"]()
        robot = SimpleNamespace(x=0., y=0., yaw=0.)
        first = np.array([[1.1, .5, .6], [1.6, -.1, .6]])
        self.assertEqual(len(evidence.confirm(first, robot, 1.)), 0)
        robot.x, robot.yaw = .1, math.pi/2
        second = np.array([[.5, -1., .6], [1.6, -.1, .6]])
        np.testing.assert_allclose(evidence.confirm(second, robot, 1.1), first[:1, :2])
        self.assertEqual(len(evidence.confirm(second, robot, 1.7)), 0)
        self.assertEqual(len(evidence.confirm(second[:0], robot, 1.8)), 0)

    def test_only_temporary_stereo_hits_expire(self):
        import numpy as np
        robot = SimpleNamespace(x=0., y=0., yaw=0.)
        evidence = self.stereo["StereoEvidence"]()
        info = SimpleNamespace(width=80, height=50, resolution=.05, origin=SimpleNamespace(position=robot))
        xyz = np.array([[1.12, .52, .6], [1.62, .12, .6], [2.92, .22, .6]])
        survey = np.zeros((50, 80), np.int8)
        survey[10, 22], survey[4, 4] = -1, 100
        evidence.observe(xyz, robot, 1., info)
        self.assertFalse(evidence.last_hit)
        evidence.observe(xyz, robot, 1.1, info)
        costs = survey.copy()
        evidence.overlay(costs, 1.2)
        self.assertEqual((costs[10, 22], costs[2, 32], costs[4, 58]), (-1, 100, 0))
        costs = survey.copy()
        evidence.overlay(costs, 4.)
        np.testing.assert_equal(costs, survey)
        self.assertFalse(evidence.last_hit)

    def test_rolling_angle_and_imu_heading(self):
        odom = self.stereo["Odometry"]()
        forward = (1., 0., 0., 0.)
        odom.update(0., forward, 2., 0.)
        odom.update(.1, forward, .95, .05)
        self.assertAlmostEqual(odom.x, .3)
        self.assertAlmostEqual(odom.y, 0.)
        left = (math.sqrt(.5), 0., math.sqrt(.5), 0.)
        odom.update(.2, left, 1., 0.)
        odom.update(.3, left, 0., 0.)
        self.assertAlmostEqual(odom.x, .3)
        self.assertAlmostEqual(odom.y, .3)
        self.assertAlmostEqual(odom.yaw, math.pi/2)

    def test_stereo_range_and_rejection_of_isolated_returns(self):
        import numpy as np
        camera = {"fx": 128., "fy": 128., "baseline_m": .1, "cx": 255.5, "cy": 127.5}
        points = self.stereo["points"]
        disp = np.zeros((256, 512), dtype=np.int16)
        self.assertEqual(points(disp, camera, 0.).shape, (0, 3))
        disp[:, 248:256] = 8*16
        self.assertEqual(len(points(disp, camera, 0.)), 0)
        disp[:, 256:264] = 8*16
        xyz = points(disp, camera, 0.)
        self.assertEqual(xyz.shape, (8, 3))
        np.testing.assert_allclose(xyz[4], [1.6+.217, .05, .78], atol=1e-6)
        self.assertEqual(len(points(disp, camera, 1.)), 0)

    def test_heading_calibration_is_incremental_across_wrap(self):
        odom = self.stereo["Odometry"](yaw_gain=.97)
        for i, deg in enumerate([170, 180, 190, 190]):
            half = math.radians(deg)*.5
            odom.update(i*.1, (math.cos(half), 0., math.sin(half), 0.), 0., 0.)
        self.assertAlmostEqual(math.degrees(odom.yaw), 19.4)
        self.assertAlmostEqual(odom.rate, 0.)

    def test_open_floor_requires_the_stereo_gradient(self):
        import numpy as np
        camera = {"fx": 130., "fy": 130., "baseline_m": .1, "cx": 255.5, "cy": 127.5}
        rays = self.stereo["floor_rays"]
        disp = np.zeros((256, 512), dtype=np.int16)
        self.assertEqual(len(rays(disp, camera, 0.)), 0)
        disp.fill(12*16)
        self.assertEqual(len(rays(disp, camera, 0.)), 0)
        for pitch in (0., -.12, .08):
            s, c = math.sin(pitch), math.cos(pitch)
            down = (np.arange(256)-127.5)/130.
            d = 13.*(c*down-s)/(.30+.217*s+.48*c)
            disp[:] = np.maximum(0., np.round(16*d[:, None]))
            floor = rays(disp, camera, pitch)
            self.assertEqual(len(floor), 64)
            self.assertTrue(np.all(floor[:, 2] == 0.))
            disp[-60:, :] = 0
            self.assertEqual(len(rays(disp, camera, pitch)), 0)

    def test_memory_follows_the_robot_across_goals(self):
        memory = runpy.run_path(str(ROOT / "experience.py"))["TravelMemory"]()
        for i in range(26):
            memory.observe(.06*i, 0.)
        for _ in range(90):
            memory.observe(1.51, 0.)
        self.assertEqual(memory.visits.max(), 1)
        memory.new_task()
        self.assertGreater(memory.visits.sum(), 0)
        for i in range(25, -1, -1):
            memory.observe(.06*i, 0.)
        self.assertEqual(memory.visits.max(), 2)
        self.assertEqual(memory.penalty.max(), 0.)
        costs = memory.costs(1.)
        self.assertLess(costs[240, 240], costs[50, 50])
        for i in range(25):
            memory.observe(.06*i, 0.)
        before = memory.penalty.max()
        self.assertGreater(before, 0.)
        memory.new_task()
        self.assertLess(memory.costs(46.).max(), 100)
        self.assertAlmostEqual(memory.penalty.max(), .5*before)

    def test_closing_a_loop_has_a_soft_cost(self):
        memory = runpy.run_path(str(ROOT / "experience.py"))["TravelMemory"]()
        for i in range(120):
            memory.observe(math.cos(i*.06), math.sin(i*.06))
        self.assertGreater(memory.penalty.max(), 0.)
        self.assertLess(memory.costs(20.).max(), 100)
