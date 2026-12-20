"""Test the stereo policy with no editor or access to simulated transforms."""
import importlib.util
import json
from pathlib import Path
import runpy
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
from kinetica.node_worker import Program, signature  # noqa: E402

SCENE = ROOT / "examples/scenes/depz/depz_stereo_brain.kscene"
SCRIPTS = Path(str(SCENE) + ".graph")
HAS_VISION = all(importlib.util.find_spec(name) for name in ("cv2", "numpy"))


def node(name="pilot", mode="trained"):
    file = SCRIPTS / (name + ".py")
    return Program(dict(path=str(file), source=file.read_text(), weight_mode=mode))


class StereoBrain(unittest.TestCase):
    def test_only_local_observations(self):
        graph = json.loads(Path(str(SCENE) + ".graph.json").read_text())
        nodes = {n["id"]: n for n in graph["nodes"]}
        self.assertEqual(nodes[17]["outputs"], ["throttle", "turn"])
        policy = signature((SCRIPTS / nodes[17]["file"]).read_text())
        self.assertEqual(policy["layers"], [26, 40, 16, 2])
        self.assertFalse(any(n["type"] in ("lidar", "gnss") for n in nodes.values()))
        self.assertEqual([n["object"] for n in nodes.values() if n["type"] == "stereo"], [83])
        edges = {(w["from"], nodes[w["from"]]["outputs"][w["out"]], w["to"],
                  nodes[w["to"]]["inputs"][w["in"]]) for w in graph["wires"]}
        source = runpy.run_path(str(SCENE) + ".graph.py")["graph"].document()
        self.assertEqual(edges, {(w["from"], w["out"], w["to"], w["in"]) for w in source["wires"]})
        self.assertFalse(any(w[0] in (18, 16) for w in edges))
        self.assertIn((23, "camera", 17, "camera"), edges)
        self.assertIn((1, "bodyOrientation", 25, "attitude"), edges)
        self.assertIn((23, "camera", 25, "front"), edges)
        for port in ("throttle", "turn"):
            self.assertIn((17, port, 27, port), edges)
            self.assertIn((27, port, 7, port), edges)

    def test_guard_is_not_a_pilot(self):
        safety = node("stop")
        for i, (age, depth, expected) in enumerate([
                (0., 1.4, [0., 0.]), (.1, 1.4, [.31, -.2]), (.1, .73, [0., -.2]),
                (.1, .80, [0., -.2]), (.5, 1.4, [0., 0.]), (.1, 1.4, [.31, -.2])]):
            self.assertEqual(safety.evaluate(dict(ns=2_000_000_000 + i*16_666_667,
                                                  inputs=[.31, -.2, age, depth]))["values"], expected)

    def test_face_memory_requires_two_observations_and_expires(self):
        route = node("reference")
        empty = (0., 0., 0.)
        def step(i, a=empty, b=empty, x=0., z=0.):
            return route.evaluate(dict(ns=i*16_666_667, inputs=[x, z, 0., a, b]))["values"][5]
        a, b = (.48, 0., .78), (.91, 0., .51)
        self.assertEqual(step(0, a, b), 0.)
        self.assertEqual(step(1, a, b), 0.)
        self.assertEqual(step(2, a, (.90, 0., .51)), 1.)
        self.assertEqual(step(3), 1.)
        self.assertEqual(step(4, x=4., z=4.), 0.)


@unittest.skipUnless(HAS_VISION, "OpenCV and NumPy required")
class Inference(unittest.TestCase):
    def test_heading_wrap_and_missing_exposure(self):
        import numpy as np
        program = runpy.run_path(str(SCRIPTS / "pose.py"))
        odom = program["Odometry"]()
        def q(yaw):
            return (np.cos(yaw/2), 0., -np.sin(yaw/2), 0.)
        odom.history.extend([(1., 0., 0., q(3.1)), (1.1, 0., 0., q(-3.1))])
        self.assertIsNone(odom.headings(.8, 1.1))
        self.assertIsNone(odom.headings(1., 1.2))
        self.assertAlmostEqual(abs(odom.headings(1., 1.05)[1]), np.pi)
        heading = odom.headings(1., 1.1)
        motion = program["motion"]["Motion"](1., np.eye(3), np.array([.03, 0., 0.]), 120)
        disparity = np.full((256, 512), 320, np.int16)
        odom.pose.observe(1.1, disparity, 333., .1, motion, heading)
        pose = odom.pose.sample(1.1)
        self.assertAlmostEqual(pose.x_m, -.03)
        self.assertAlmostEqual(pose.z_m, 0.)
        self.assertAlmostEqual(pose.yaw, -3.1)
        odom.pose.observe(1.3, disparity, 333., .1, None, heading)
        missing = odom.pose.sample(1.3)
        self.assertEqual(missing.x_m, pose.x_m)
        self.assertAlmostEqual(missing.age_s, .2)

    def test_policy_reacts_to_depth_and_both_sides_of_an_obstacle(self):
        import numpy as np
        def predict(disparity, context=(0.,)*5, proximity=0.):
            brain = node()
            frame = (np.full((256, 512), disparity, np.int16), 333., .1)
            for i in range(7):
                packet = dict(ns=i*80_000_000, inputs=[{"frame": frame}, 0., .48, .2, 0., *context, proximity])
                out = brain.evaluate(packet)
            return out["values"]

        self.assertGreater(predict(160)[0], predict(640)[0]+.10)
        self.assertGreater(predict(160, (1., 1., 0., 0., -.20))[1], .20)
        self.assertLess(predict(160, (1., 1., 0., 0., .23))[1], -.20)
        self.assertEqual(predict(0), [0., 0.])
        flank = (1., -.4, .85, .2, 0.)
        self.assertLess(predict(160, flank, 1.)[1], predict(160, flank, -1.)[1])

    def test_exposure_clock_loss_and_zero_weights(self):
        import numpy as np
        frame = (np.full((256, 512), 160, np.int16), 333., .10)
        for mode in ("trained", "zero"):
            brain = node(mode=mode)
            def tick(i, stamp, data=frame):
                cam = {"frame": data, "time": stamp}
                return brain.evaluate(dict(ns=2_000_000_000+i*50_000_000,
                                           inputs=[cam, .22, .48, .2, 0., 0., 0., 0., 0., 0., 0.]))
            tick(0, 2.)
            for j in range(1, 8):
                out = tick(j, 2.+j*.049)
            self.assertEqual(len(brain.env["memory"].frames), 6)
            self.assertEqual(out["values"] == [0., 0.], mode == "zero")
            self.assertEqual(len(out["network"]["stages"]), 7)
            self.assertEqual(len(brain.ready["weights"]), 3)
            self.assertEqual(tick(8, 2.+7*.049)["values"], out["values"])
            self.assertEqual(tick(9, 2.44, None)["values"], [0., 0.])
            self.assertEqual(tick(10, 2.6)["values"], [0., 0.])
            self.assertEqual(tick(11, 2.)["values"], [0., 0.])
            tick(12, 2.59)
            self.assertEqual(len(brain.env["memory"].frames), 1)

    @unittest.skipUnless(importlib.util.find_spec("torch"), "PyTorch required for parity")
    def test_numpy_matches_torch_for_temporal_windows(self):
        import numpy as np
        import torch
        from train_stereo_brain import Brain, examples
        torch.set_num_threads(2)
        live = node().env
        model = Brain().eval()
        model.load_state_dict({name: torch.from_numpy(w) for name, w in live["p"].items()})
        images, state, _ = examples(8, "cpu", torch.Generator().manual_seed(492))
        proximity = torch.linspace(-1., 1., 6)[None, :, None].expand(8, -1, -1)
        state = torch.cat((state, proximity), -1)
        with torch.no_grad():
            expected = model(images, state).numpy()
        for sequence, controls, outputs in zip(images, state, expected):
            memory = live["Memory"]()
            for j, (image, scalar, reference) in enumerate(zip(sequence, controls, outputs)):
                memory.update(1, j*.1, live["encode"](image.numpy()))
                actual = memory.predict(scalar.numpy())[-1]
                np.testing.assert_allclose(actual, reference, atol=1e-5)


if __name__ == "__main__":
    unittest.main()
