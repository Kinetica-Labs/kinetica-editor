"""Check stereo-only inputs, the inspector and training/inference parity."""
import json
import runpy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

try:
    import cv2  # noqa: F401
    import numpy as np
except ImportError as exc:
    raise unittest.SkipTest("Stereo CNN requires NumPy and OpenCV") from exc


ROOT = Path(__file__).resolve().parents[1]
GRAPH = ROOT/"examples/scenes/two_wheels_stereo_cnn.kscene.graph"
SPRINT = ROOT/"examples/scenes/two_wheels_stereo_sprint.kscene.graph"


def pilot(mode="trained"):
    return runpy.run_path(str(GRAPH/"pilot.py"), init_globals={"KINETICA_WEIGHT_MODE": mode})


class StereoCnnTests(unittest.TestCase):
    def test_lap_requires_forward_progress_and_penalizes_hits(self):
        from stereo_circuit import lap_score, wall_pairs

        centre = wall_pairs(SPRINT.with_suffix("")).mean(axis=1)
        loop = np.vstack([centre, centre[0]])
        samples = [{"x": x, "z": z, "y": .66, "wall_N": 0., "time": i / 4}
                   for i, (x, z) in enumerate(loop)]
        elapsed = len(centre) / 4
        self.assertEqual(lap_score(centre, samples), (elapsed, 0, elapsed))
        self.assertIsNone(lap_score(centre, samples[::-1])[0])
        partial = samples[:len(samples) // 2]
        self.assertIsNone(lap_score(centre, (partial + partial[::-1]) * 2)[0])
        samples[4]["wall_N"] = 2.
        self.assertEqual(lap_score(centre, samples), (elapsed, 1, elapsed + 1000))

    def test_sprint_steering_and_export(self):
        try:
            import torch
        except ImportError:
            self.skipTest("Training framework is optional")
        from train_stereo_cnn import Pilot, supervise

        labels = torch.tensor([[0., 0.], [0., .29], [0., -.29], [0., .58]])
        actions = supervise(labels, 1.2)
        self.assertAlmostEqual(actions[0, 0].item() * 1.28, 1.2, delta=1e-6)
        self.assertGreater(actions[0, 0], actions[1, 0])
        self.assertGreater(actions[1, 0], actions[3, 0])
        self.assertEqual(actions[1, 0], actions[2, 0])
        self.assertEqual(actions[1, 1], -actions[2, 1])
        with self.assertRaises(ValueError):
            supervise(labels, 1.3)
        node = runpy.run_path(str(SPRINT/"pilot.py"))
        self.assertEqual(node["MAX_STICK"], 1.2 / 1.28)
        self.assertNotEqual(node["KINETICA_WEIGHT_ID"], pilot()["KINETICA_WEIGHT_ID"])
        model = Pilot().eval()
        with torch.no_grad():
            for parameter, data in zip(model.parameters(), (p for pair in node["layers"] for p in pair)):
                parameter.copy_(torch.from_numpy(data))
            images = np.random.default_rng(334).random((6, 2, 32, 64), dtype=np.float32)
            limit = node["MAX_STICK"]
            expected = model(torch.from_numpy(images)).numpy().clip([-limit, -1.], [limit, 1.])
            actual = [node["encode"](image)[0][-1] for image in images]
            np.testing.assert_allclose(actual, expected, atol=1e-5)

    def test_only_stereo_reaches_pilot(self):
        for folder in (GRAPH, SPRINT):
            with self.subTest(scene=folder.name):
                self.check_stereo_graph(folder)

    def check_stereo_graph(self, folder):
        graph = json.loads(Path(str(folder)+".json").read_text(encoding="utf-8"))
        nodes = {n["id"]: n for n in graph["nodes"]}
        self.assertEqual(nodes[17]["inputs"], ["camera"])
        self.assertEqual(nodes[24]["type"], "stereo")
        self.assertEqual([w for w in graph["wires"] if w["to"] == 17],
                         [{"from": 24, "out": 0, "to": 17, "in": 0}])
        self.assertEqual([(w["out"], w["to"], w["in"]) for w in graph["wires"] if w["from"] == 17],
                         [(0, 4, 0), (1, 4, 1)])
        self.assertNotIn("\n  lidar ", folder.with_suffix("").read_text(encoding="utf-8"))

    def test_mask_and_every_corner(self):
        pool = pilot()["vision"]["pool"]
        blank = np.zeros((256, 512), np.int16)
        self.assertFalse(pool(blank, 130., .1).any())
        blank[::255, ::511] = 13 * 16
        image = pool(blank, 130., .1)
        self.assertEqual(image.shape, (2, 32, 64))
        np.testing.assert_allclose(image.sum((1, 2)), [4/64/3.5, 4/64])
        np.testing.assert_allclose(image[1, ::31, ::63], 1/64)
        with self.assertRaises(ValueError):
            pool(blank[:128], 130., .1)

    def test_stale_frames_and_weight_switch(self):
        image = np.random.default_rng(25).random((2, 32, 64), dtype=np.float32)
        for mode in ("zero", "random", "trained"):
            node = pilot(mode)
            stream = node["stream"]
            stream.thread = Mock()
            stream.thread.is_alive.return_value = True
            compute = node["compute"]
            self.assertEqual(compute({"sensor": 24}, dt=0.), (0., 0.))
            stream.latest = (1, 0., node["encode"](image))
            stick = compute({"sensor": 24}, dt=.02)
            frame = compute.__globals__["kinetica_frame"]
            self.assertEqual(tuple(map(len, frame["layers"])), (64, 24, 8, 2))
            self.assertEqual(tuple(frame["layers"][-1]), stick)
            self.assertEqual(len(frame["stages"]), 5)
            self.assertEqual(stick == (0., 0.), mode == "zero")
            for _ in range(16):
                stick = compute({"sensor": 24}, dt=.02)
            self.assertEqual(stick, (0., 0.))
            self.assertIsNone(compute.__globals__["kinetica_frame"])
            stream.latest = (1, .34, node["encode"](image))
            self.assertEqual(compute({"sensor": 28}, dt=.02), (0., 0.))

    def test_missing_tiles_stop_or_mask_both_channels(self):
        stream = pilot()["stream"]
        stream.encode = lambda image: image
        image = np.ones((2, 32, 64), dtype=np.float32)
        stream.drop = .25
        masked = stream.observe(image)
        np.testing.assert_array_equal(masked[0], masked[1])
        self.assertTrue(.65 < masked.mean() < .85)
        self.assertTrue(image.all())
        stream.drop = 1.
        self.assertIsNone(stream.observe(image))
        stream.drop = 0.
        self.assertIsNone(stream.observe(np.zeros_like(image)))

    def test_export_matches_torch(self):
        try:
            import torch
        except ImportError:
            self.skipTest("Training framework is optional")
        model = runpy.run_path(str(ROOT/"tools/train_stereo_cnn.py"))["Pilot"]()
        node = pilot()
        with torch.no_grad():
            for parameter, data in zip(model.parameters(), (p for pair in node["layers"] for p in pair)):
                parameter.copy_(torch.from_numpy(data))
            with tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp)/"model.npz"
                model.export(path)
                with np.load(path) as actual, np.load(GRAPH/"model.npz") as saved:
                    self.assertEqual(set(actual), set(saved))
                    for k in saved:
                        np.testing.assert_array_equal(actual[k], saved[k])
            images = np.random.default_rng(33).random((6, 2, 32, 64), dtype=np.float32)
            expected = model(torch.from_numpy(images)).numpy().clip([-.52, -1.], [.52, 1.])
            actual = [node["encode"](image)[0][-1] for image in images]
            np.testing.assert_allclose(actual, expected, atol=1e-5)
