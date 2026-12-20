"""Local navigation contracts. No simulator truth, ROS or neural checkpoint required."""
import json
import math
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import unittest

from slalom_crossing import ROOT, SCENE, crossing, write_course


GRAPH = Path(str(SCENE) + ".graph")
MODEL = runpy.run_path(str(GRAPH / "mppi.py"))
WORKER = runpy.run_path(str(ROOT / "clients/python/kinetica/node_worker.py"))
Planner = MODEL["Planner"]
Tracker = MODEL["Tracker"]


class MppiTests(unittest.TestCase):
    def test_sensor_and_motor_boundary(self):
        doc = json.loads(Path(str(SCENE) + ".graph.json").read_text())
        nodes = {n["id"]: n for n in doc["nodes"]}
        connections = {(w["to"], nodes[w["to"]]["inputs"][w["in"]]):
                       (w["from"], nodes[w["from"]]["outputs"][w["out"]]) for w in doc["wires"]}
        for n in nodes.values():
            if n["type"] != "code":
                continue
            spec = WORKER["signature"]((GRAPH/n["file"]).read_text())
            self.assertEqual(n["inputs"], spec["names"])
            for field in ("outputs","returns","channels"):
                self.assertEqual(n[field], spec[field])
            self.assertEqual(n.get("paths", False), spec.get("paths", False))
        self.assertTrue(nodes[17]["pinned"])
        self.assertEqual({key: v for (n,key),v in connections.items() if n == 17}, {
            "pos_x": (26,"pos_x"), "pos_z": (26,"pos_z"), "yaw_bias": (26,"yaw_bias"),
            "goal": (16,"position"), "scan": (24,"obstacles"), "attitude": (1,"bodyOrientation"),
            "speed_mps": (22,"speed_mps")})
        for key in ("turn", "throttle"):
            self.assertEqual(connections[4,key], (17,key))

    def test_mirror_and_clearance(self):
        for z in (.39, .48):
            def solve(side):
                result, plan = Planner().plan((0.,0.,0.,.32,0.), (0.,3.,False), [(.70,side)], False)
                for x, y in plan["selected"][0]:
                    self.assertGreaterEqual(math.hypot(x-.70, y-side), MODEL["RADIUS"])
                self.assertTrue(plan["rejected"])
                self.assertIsNotNone(WORKER["path_frame"](plan))
                return result
            left, right = solve(z), solve(-z)
            self.assertLess(left.turn, -.05)
            self.assertAlmostEqual(left.turn, -right.turn)
            self.assertAlmostEqual(left.throttle, right.throttle)

    def test_same_location_opposite_velocity(self):
        def solve(v):
            return Planner().plan((0.,0.,0.,.4,0.), (0.,4.,False), [], False,
                                  ((.95,-1.,0.,v,.25),))
        braking, plan = solve(.8)
        clear, _ = solve(-.8)
        self.assertLess(braking.throttle, .05)
        self.assertGreater(clear.throttle, .65)
        self.assertEqual(len(plan["moving"][0]), MODEL["HORIZON"]+1)
        self.assertTrue(plan["rejected"])

    def test_cluster_motion_uses_distinct_scans(self):
        tracker = Tracker()
        for i in range(4):
            hits = {(10,z+2*i) for z in range(-9,-4)}
            tracker.observe(i*200000000, hits, 0.,0.)
            tracker.observe(i*200000000, hits, 0.,0.)
            if i < 2:
                self.assertFalse(list(tracker.movers(0.)))
        motion, = tracker.movers(.05)
        self.assertAlmostEqual(motion[3],1.,delta=.2)
        self.assertFalse(list(tracker.movers(.5)))
        for i in range(4,10):
            tracker.observe(i*200000000, hits, 0.,0.)
        self.assertFalse(list(tracker.movers(.0)))

    def test_stop_on_stale_lidar_and_invalid_pose(self):
        driver = runpy.run_path(str(GRAPH / "mppi.py"))["compute"]
        def step(x):
            return driver(x,0.,(2.,0.,0.),dict(sample_ns=0,ranges=[0.]*360),
                          (1.,0.,0.,0.),0.,0.,dt=.05)
        self.assertGreater(step(0.).throttle, .3)
        for _ in range(14):
            u = step(0.)
        self.assertEqual(u,(0.,0.))
        self.assertIsNone(driver.__globals__["kinetica_paths"])
        self.assertEqual(step(math.nan),(0.,0.))

    def test_preview_is_bounded_and_optional(self):
        frame = WORKER["path_frame"]
        line = [(0.,0.),(1.,1.)]
        self.assertEqual(frame(dict(selected=[line]))["selected"][0][1],[1.,1.])
        for bad in (None, {}, dict(selected=[line]*2), dict(rejected=[line]*9),
                    dict(moving=[line]*9), dict(selected=[line*20]),
                    dict(selected=[[(0.,0.),(math.nan,0.)]])):
            self.assertIsNone(frame(bad))

    def test_crossing_is_a_physical_obstacle(self):
        self.assertIn("velocity 0 0 -0.800000", crossing(-.8))
        self.assertIn("kinematic 1", crossing())
        self.assertNotIn("object id 96 ", crossing(0.))

    def test_export_can_load_without_the_original_repository(self):
        with TemporaryDirectory() as directory:
            scene = Path(directory)/"demo.kscene"
            write_course(scene, editor=True)
            self.assertNotIn(str(ROOT), scene.read_text())
            self.assertTrue((scene.parent/"floor.png").is_file())
            for node in json.loads(Path(str(scene)+".graph.json").read_text())["nodes"]:
                if node["type"] == "code":
                    module = runpy.run_path(str(Path(str(scene)+".graph")/node["file"]))
                    self.assertTrue(callable(module["compute"]))
            with self.assertRaises(FileExistsError):
                write_course(scene, editor=True)
