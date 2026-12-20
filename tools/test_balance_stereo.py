"""Graph construction and perception checks for the stereo balance examples."""
import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import runpy
import tempfile
import unittest
from unittest.mock import patch

import ke_editor
import ke_graph_live
import kinetica
from kinetica.node_worker import Program


SCENES = Path(ke_editor.EDITOR_DIR) / "examples/scenes/depz"
VISUAL = SCENES / "depz_balance_stereo.kscene"
GPS = SCENES / "depz_balance_gps.kscene"
MEMORY = SCENES / "depz_balance_memory.kscene"
CHASE = SCENES / "depz_balance_chase.kscene"
IDENTITY = (1., 0., 0., 0.)


def code(scene):
    path = Path(str(scene)+".graph") / "navigate.py"
    return Program({"path": str(path), "source": path.read_text(encoding="utf8")})


class Assembly(unittest.TestCase):
    def test_fan_out_and_independent_steps(self):
        graph = kinetica.Graph()
        for i, name in enumerate(("a", "b", "c"), 1):
            graph.node(name, "node", name, id=i, x=i*10, y=0)
        graph.connect("a.x", "b.y")
        graph.connect("a.x", "c.y")
        with self.assertRaises(ValueError):
            graph.connect("b.x", "c.y")
        with self.assertRaises(ValueError):
            graph.node("other", "node", "Other", id=1, x=0, y=0)
        with self.assertRaises(ValueError):
            graph.connect("missing.x", "c.z")
        graph.document()["nodes"][0]["id"] = 100
        self.assertEqual(next(graph.steps())[1]["id"], 1)

    def test_gps_and_visual_inputs_are_distinct(self):
        for scene, expected in [(VISUAL, {("camera", 23), ("attitude", 1), ("wheel", 6), ("pitch", 6)}),
                                (GPS, {("camera", 23), ("attitude", 1), ("fix", 14), ("goal", 16)})]:
            graph = ke_graph_live.load(Path(str(scene)+".graph.py")).document()
            self.assertEqual({(w["in"], w["from"]) for w in graph["wires"] if w["to"] == 17}, expected)
            self.assertEqual(sum(n["type"] == "gnss" for n in graph["nodes"]), int(scene == GPS))
            self.assertEqual([w for w in graph["wires"] if w["from"] == 18], [])
            cameras = {n["id"]: n["object"] for n in graph["nodes"]
                       if n["type"] == "stereo" and n.get("depth_preview")}
            self.assertEqual(cameras, {23: 83, 24: 84} if scene == GPS else {23: 83})
            self.assertFalse(any(w["from"] == 24 for w in graph["wires"]))

    def test_moving_marker_is_not_a_control_input(self):
        routes = []
        for scene in (CHASE, MEMORY):
            graph = ke_graph_live.load(Path(str(scene)+".graph.py")).document()
            expected = {("front", 23)}
            if scene == CHASE:
                expected.update({("rear", 24), ("pitch", 6)})
            else:
                expected.update({("attitude", 1), ("odom_x", 25), ("odom_z", 25)})
                self.assertTrue(next(n for n in graph["nodes"] if n["id"] == 17)["pinned"])
                self.assertEqual({n["object"] for n in graph["nodes"] if n.get("object") and
                                  any(w["from"] == n["id"] for w in graph["wires"])},
                                 {78, 79, 80, 83})
            self.assertFalse(any(n.get("object") == 16 for n in graph["nodes"]))
            self.assertEqual({(w["in"], w["from"]) for w in graph["wires"] if w["to"] == 17}, expected)
            self.assertFalse(any(w["from"] == 18 for w in graph["wires"]))
            self.assertFalse(any(n["type"] == "gnss" for n in graph["nodes"]))
            self.assertEqual({n["id"]: n["object"] for n in graph["nodes"] if n["type"] == "stereo"},
                             {23: 83} if scene == MEMORY else {23: 83, 24: 84})
            source = scene.read_text(encoding="utf8")
            self.assertNotIn("gnss", source.lower())
            if scene == MEMORY:
                self.assertEqual(source.count("stereo width"), 1)
                self.assertEqual(source.count("projector 0"), 1)
                snapshot = json.loads(Path(str(scene)+".graph.json").read_text(encoding="utf8"))
                nav = next(n for n in snapshot["nodes"] if n["id"] == 17)
                self.assertEqual(nav["inputs"], ["front", "attitude", "odom_x", "odom_z"])
                self.assertNotIn("rear_s", nav["outputs"])
            self.assertIn("path speed 0.235 loop 1 smooth 1", source)
            route = [(p[1], p[3]) for line in source.splitlines()
                     if (p := line.split()) and p[0] == "waypoint"]
            self.assertGreater(len(route), 10)
            routes.append(route)
        self.assertEqual(*routes)

    def test_watch_reloads_only_after_a_change(self):
        class Editor:
            revision = 0

            def graph_compile(self, document=None, revision=None, apply=False):
                if apply:
                    assert revision == self.revision
                    self.revision += 1
                return {"revision": self.revision, "document": document}

        ed = Editor()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "sample.graph.py"
            source = "import kinetica\ngraph = kinetica.Graph()\n"
            path.write_text(source)
            calls = []

            def next_file(seconds):
                calls.append(seconds)
                if len(calls) == 2:
                    path.write_text(source + "graph.node('a', 'imu', 'A', id=1, x=0, y=0)\n")
                if len(calls) == 3:
                    raise KeyboardInterrupt

            with patch.object(ke_graph_live.time, "sleep", side_effect=next_file), \
                    contextlib.redirect_stdout(io.StringIO()), self.assertRaises(KeyboardInterrupt):
                ke_graph_live.run(ed, path, watch=True, save=True)
            self.assertEqual(ed.revision, 2)
            self.assertEqual(json.loads(path.with_suffix(".json").read_text())["nodes"][0]["id"], 1)

    @unittest.skipUnless(os.getenv("KE_GRAPH_EDITOR_TEST") == "1", "requires the built editor")
    def test_stereo_replay_matches_snapshot(self):
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {
            "XDG_CONFIG_HOME": root, "XDG_DATA_HOME": root, "KE_JOURNAL": root + "/ops.jsonl"
        }), ke_editor.hidden() as ed:
            self.addCleanup(ed.close)
            world = kinetica.Scene(client=ed)
            sdk = world.editor
            for scene in (VISUAL, MEMORY, CHASE, GPS):
                ed.scene_open(file=str(scene))
                if scene in (MEMORY, CHASE):
                    target = world.objects["Куб-цель"]
                    self.assertEqual(target.camera_ghost, scene == MEMORY)
                    target.camera_ghost = scene != MEMORY
                    self.assertEqual(target.camera_ghost, scene != MEMORY)
                    self.assertTrue(target.visible)
                    self.assertAlmostEqual(target.opacity, .42)
                    target.camera_ghost = scene == MEMORY
                ke_graph_live.run(sdk, Path(str(scene)+".graph.py"), replay=.001)
                self.assertEqual(ed.graph_compile()["document"],
                                 json.loads(Path(str(scene)+".graph.json").read_text(encoding="utf8")))
                if scene == MEMORY:
                    self.assertEqual(ed.ui_show_signals(mode="cameras")["count"], 1)
            self.assertEqual(ed.ui_show_signals(mode="cameras")["count"], 2)
            for sensor, x, yaw in ((83, .217, 0), (84, -.217, 180)):
                mount, pose, optics = ed.scene_get(id=sensor)["lines"][1:]
                self.assertEqual(mount[-2:], ["parent", 73])
                self.assertEqual(pose[2:9], [x, .12, 0, "rotation", -90, yaw, 0])
                self.assertEqual(optics[1:9], ["width", 512, "height", 256, "fov", 75, "baseline", .1])
                self.assertEqual(ed.ui_show_signals(key=f"camera/{sensor}")["count"], 1)


@unittest.skipUnless(importlib.util.find_spec("cv2") and importlib.util.find_spec("numpy"), "needs OpenCV and numpy")
class Perception(unittest.TestCase):
    def setUp(self):
        import numpy as np
        self.np = np
        self.frame = (np.full((256, 512), 100, dtype=np.int16), 333.625, .10)

    def test_marker_and_time_alignment(self):
        v = runpy.run_path(str(VISUAL)+".graph/stereo.py")
        boxes = ((281., 127.5, 163, 163), (230., 127.5, 163, 163))
        x, z = v["marker"](boxes, 333.625, .10, 255.5, 127.5, IDENTITY)
        self.assertAlmostEqual(x, 1.031, places=2)
        self.assertAlmostEqual(z, 0.)
        self.assertIsNone(v["marker"]((None, boxes[1]), 333.625, .10, 255.5, 127.5, IDENTITY))
        history = ((1., 1., 0., IDENTITY), (2., 3., 4., (-1., 0., 0., 0.)))
        self.assertIsNone(v["pose_at"](history, .5))
        px, pz, q = v["pose_at"](history, 1.5)
        self.assertEqual((px,pz), (2., 2.))
        self.np.testing.assert_allclose(q, IDENTITY)

    def test_visual_reacquires_after_two_observations(self):
        p = code(VISUAL)
        args = [{"sensor":83}, IDENTITY, 0., 0.]
        p.evaluate({"inputs": args, "ns":0})
        stream = p.env["stream"]
        boxes = ((281., 127.5, 163, 163), (230., 127.5, 163, 163))
        with patch.object(stream, "read") as read:
            for k in range(1, 101):
                read.return_value = (83, k*.02, *self.frame, (None,None) if k <= 98 else boxes)
                values = p.evaluate({"inputs": args, "ns":k*20000000})["values"]
                if k == 98:
                    self.assertGreater(values[1], 0.)
                if k == 99:
                    self.assertEqual(values[2], 0.)
            self.assertEqual(values[2], 1.)
            self.assertGreater(values[0], 0.)
            for k in range(101, 125):
                values = p.evaluate({"inputs": args, "ns":k*20000000})["values"]
            self.assertEqual(values[:3], [0.,0.,0.])

    def test_chase_uses_only_current_pair_and_brakes_on_loss(self):
        env = code(CHASE).env
        follow = env["follow"]
        boxes = ((281., 127.5, 163, 163), (230., 127.5, 163, 163))
        pair = (83, 2., *self.frame, boxes)
        lost = (*pair[:-1], (None, None))
        expected = follow(pair, None, 0., 2.)
        self.assertGreater(expected.throttle, 0.)
        self.assertAlmostEqual(expected.range_m, 1.031, places=2)
        self.assertEqual(follow(lost, None, 0., 2.).throttle, 0.)
        self.assertEqual(follow(pair, None, 0., 2.), expected)
        self.assertEqual(follow(None, pair, 0., 2.)[:2], (0., 0.))
        clipped = (*pair[:-1], ((30., 127., 75, 50), None))
        single = follow(clipped, None, 0., 2.)
        self.assertEqual(single.throttle, 0.)
        self.assertLess(single.turn, 0.)
        self.assertGreater(follow(lost, clipped, 0., 2.).turn, 0.)
        invalid = (83, 2., self.np.zeros_like(self.frame[0]), *pair[3:])
        self.assertEqual(follow(invalid, None, 0., 2.).throttle, 0.)
        with patch.object(env["streams"][0], "read", return_value=pair):
            for now in (1.9, 2.33):
                self.assertIsNone(env["frame"]({"sensor": 83}, env["streams"][0], now))

    def test_memory_uses_front_camera_without_along_wall_correction(self):
        p = code(MEMORY)
        walls = p.env["walls"]["WallMap"]()
        for distance, heading in ((1., 0.), (-1., self.np.pi)):
            walls.observe([(distance, k*.04) for k in range(-12, 13)], 0., 0., heading)
        self.assertEqual(len(walls.anchors), 2)
        walls.observe([(1., k*.04) for k in range(-12, 13)], .08, .03, 0.)
        self.assertEqual(walls.matches, 1)
        x, z = walls.pose(.08, .03)
        self.assertLess(abs(x), .08)
        self.assertAlmostEqual(z, .03)
        args = [{"frame":self.frame}, IDENTITY, 0., 0.]
        for k in range(85):
            reply = p.evaluate({"inputs":args, "ns":k*20000000})
            values = reply["values"]
        self.assertGreater(values[0], 0.)
        self.assertEqual(values[-2:], [1., 0.])
        self.assertTrue(reply["paths"]["selected"])
        lines = reply["paths"]["moving"]
        self.assertEqual(lines[0][-1], lines[1][0])
        self.assertEqual(lines[1][-1], lines[0][0])
        args[0] = {"frame":None}
        for k in range(85, 108):
            values = p.evaluate({"inputs":args, "ns":k*20000000})["values"]
        self.assertEqual(values[:2], [0., 0.])

    def test_memory_does_not_command_blind_reverse(self):
        env = code(MEMORY).env
        nav = env["Navigator"]()
        nav.elapsed = 2.
        with patch.object(nav, "drive", return_value=(-.15, .25)):
            result = nav.step({"frame":self.frame}, IDENTITY, 0., 0., .02, 2.)
        self.assertEqual((result.throttle, result.turn), (0., .25))

    def test_mission_progress_is_local_and_ordered(self):
        route = runpy.run_path(str(MEMORY)+".graph/route.py")
        survey = route["Route"]()
        start = survey.target(0., 0.)
        for _ in range(500):
            self.assertEqual(survey.target(0., 0.), start)
        bypass = survey.target(0., 0., lambda x, z: (x, z) == start)
        self.assertNotEqual(bypass, start)
        self.assertEqual(survey.index, 0)
        self.assertEqual(survey.target(0., 0., lambda x, z: True), start)
        for i, point in enumerate(route["POINTS"]):
            self.assertEqual(survey.index, i)
            survey.target(*point)
        self.assertEqual((survey.index, survey.lap), (0, 1))

    def test_stereo_motion_scales_tracks_and_respects_rear_mount(self):
        import cv2
        np = self.np
        motion = code(MEMORY).env["motion"]
        # 4 pixels at 2 m with 200 px focal length correspond to 40 mm.
        gray = np.random.default_rng(12).integers(0, 240, (192, 320), dtype=np.uint8)
        old = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        new = np.roll(old, -4, axis=1)
        disp = np.full(gray.shape, 10*16, dtype=np.int16)
        for rear, sign in ((False, 1), (True, -1)):
            tracker = motion["Tracker"](rear)
            self.assertIsNone(tracker.update((83, 0.), old, disp, 200., .10))
            delta = tracker.update((83, .10), new, disp, 200., .10)
            self.assertGreater(delta.inliers, 50)
            np.testing.assert_allclose(delta.translation, [0., 0., sign*.04], atol=.003)
            self.assertIsNone(tracker.update((83, .60), old, disp, 200., .10))
            self.assertIsNone(tracker.update((84, .65), new, disp, 200., .10))
            self.assertIsNone(tracker.update((84, .75), np.zeros_like(old), disp, 200., .10))

    def test_motion_innovation_uses_axle_and_rejects_jump(self):
        import cv2
        np = self.np
        nav = code(MEMORY).env
        motion = nav["motion"]
        for rear, sign in ((False, 1), (True, -1)):
            # Pure body rotation moves the eye around the axle, but leaves the axle fixed.
            rotation = cv2.Rodrigues(np.array((0., -.09, 0.)))[0]
            axes = np.array(((0., 0., sign), (0., -1., 0.), (sign, 0., 0.)))
            eye = np.array((sign*.217, .48, -sign*.05))
            r = axes.T @ rotation.T @ axes
            t = axes.T @ (rotation.T @ eye-eye)
            turn, shift = motion["axle_motion"](r, t, rear, .1)
            np.testing.assert_allclose(shift, 0., atol=1e-8)
            np.testing.assert_allclose(turn, rotation)
        navigator = nav["Navigator"]()
        navigator.history.append((1., 0., 0., IDENTITY))
        obs = motion["Motion"](1., np.eye(3), np.array([.03, 0., 0.]), 30)
        navigator.correct(obs, 1.1, (.02, 0., IDENTITY))
        self.assertGreater(navigator.map.pose(.02, 0.)[0], .02)
        self.assertEqual(navigator.tracked, 30)
        jump = obs._replace(translation=np.array([2., 0., 0.]))
        self.assertIsNone(motion["innovation"](jump, (0., 0.), (.02, 0.), np.eye(3), np.eye(3)))

    def test_waypoint_moves_while_out_of_sight_and_missing_depth_stops(self):
        p = code(GPS)
        args = [(0.,.3,0.), (0.,1.,0.), {"frame":self.frame}, IDENTITY]
        for k in range(85):
            values = p.evaluate({"inputs":args, "ns":k*20000000})["values"]
        self.assertEqual(values[:2], [0.,0.])
        args[1] = (-2.,1.,0.)
        values = p.evaluate({"inputs":args, "ns":85*20000000})["values"]
        self.assertGreater(abs(values[1]), .5)
        self.assertEqual(values[2], 2.)
        args[1] = (3.,1.,0.)
        self.assertGreater(p.evaluate({"inputs":args, "ns":86*20000000})["values"][0], 0.)
        args[2] = {"frame":None}
        for k in range(87, 111):
            values = p.evaluate({"inputs":args, "ns":k*20000000})["values"]
        self.assertEqual(values[:2], [0.,0.])
        self.assertGreater(values[3], .4)


if __name__ == "__main__":
    unittest.main()
