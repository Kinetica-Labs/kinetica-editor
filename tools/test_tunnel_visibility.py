"""Test course geometry, missing measurements and tensor alignment without an editor."""
import csv
import math
import runpy
import tempfile
import unittest
from pathlib import Path

try:
    import numpy as np
    import scipy  # noqa: F401 - optional dependency of the offline referee
except ImportError as exc:
    raise unittest.SkipTest("The offline referee requires numpy and scipy") from exc

from eval_route import reference
from tunnel_course import TUNNEL, Clover, Switchbacks
from tunnel_degradation import evaluate, fit
from tunnel_transfer import Transfer, check_example
from tunnel_visibility_report import METRICS, export, score


class VisibilityTests(unittest.TestCase):
    def test_transfer_reverses_travel_on_the_same_curve(self):
        forward, reverse = Transfer(), Transfer(direction=-1)
        self.assertAlmostEqual(forward.period, 50.292, places=3)
        ts = np.linspace(0., math.tau, 1001)
        f = np.array([forward.sample(t) for t in ts])
        b = np.array([reverse.sample(-t) for t in ts])
        np.testing.assert_allclose(f[0], f[-1], atol=1.e-9)
        np.testing.assert_allclose(f, b*[1, 1, -1, -1, -1, 1], atol=1.e-9)
        widths = np.array([forward.half_width(t) for t in ts])
        np.testing.assert_allclose(widths, [reverse.half_width(-t) for t in ts])
        self.assertGreaterEqual(widths.min(), .49)
        self.assertLess(max(abs(f[:, 4])*(widths+.08)), 1.)
        covers = [forward.cover(t)[0] for t in ts]
        self.assertEqual(covers, [reverse.cover(-t)[0] for t in ts])
        self.assertEqual(np.count_nonzero(np.diff(covers)), 4)

    def test_transfer_example_preserves_controller_and_sensor_configuration(self):
        check_example(False)

    def test_switchbacks_and_native_lidar_grid(self):
        course = Switchbacks()
        ts = np.linspace(0, math.tau, 1001)
        np.testing.assert_allclose(course.sample(0), course.sample(math.tau), atol=1.e-12)
        curvature = np.array([course.sample(t)[4] for t in ts])
        covered = np.array([course.cover(t)[0] for t in ts])
        self.assertEqual(np.count_nonzero(np.diff(np.sign(curvature))), 10)
        self.assertEqual(np.count_nonzero(np.diff(covered)), 6)
        self.assertLess(max(abs(k)*course.half_width(t) for k, t in zip(curvature, ts)), 1.)
        pilot = runpy.run_path(str(TUNNEL.parent/"two_wheels_switchbacks.kscene.graph"/"pilot.py"))
        native = {"sample_ns": 711, "ranges": [.8]*17, "fov_h_deg": 144., "rays_h": 17}
        calibrated = pilot["calibrated"](native)
        self.assertEqual(calibrated["sample_ns"], 711)
        self.assertEqual([i for i, d in enumerate(calibrated["ranges"]) if d > 0], list(range(6, 55, 3)))
        self.assertEqual(native["ranges"], [.8]*17)
        self.assertFalse(pilot["calibrated"](dict(native, rays_h=61))["ranges"])

    def test_held_out_course_step_and_constant(self):
        x = np.tile([7, 11, 13, 15], 3)
        course = np.repeat([0, 1, 2], 4)
        y = (x > 12).astype(float)
        self.assertEqual(fit(x, y)[2], 12)
        baseline, linear, threshold = evaluate(x, y, course)
        self.assertAlmostEqual(threshold, 0.)
        self.assertLess(threshold, linear)
        self.assertLess(linear, baseline)
        np.testing.assert_allclose(evaluate(x, np.ones_like(y), course), 0., atol=1.e-10)

    def test_clover_is_closed_with_consistent_unit_tangent(self):
        course = Clover()
        np.testing.assert_allclose(course.sample(0), course.sample(math.tau), atol=1.e-12)
        for phase in np.linspace(0, math.tau, 61):
            _, _, ux, uz, curve, _ = course.sample(phase)
            a, b = (np.asarray(course.sample(phase+dt)) for dt in (-1.e-5, 1.e-5))
            ds = np.linalg.norm(b[:2]-a[:2])
            np.testing.assert_allclose((b[:2]-a[:2])/ds, [ux, uz], atol=1.e-8)
            self.assertAlmostEqual(curve, (ux*(b[3]-a[3])-uz*(b[2]-a[2]))/ds)
            self.assertLess(abs(curve)*course.half_width(phase), 1.)

    def setUp(self):
        self.ref = reference(Clover().sample)
        self.still = {"track": [[i/10, 0., -3.32, 0., 0., 0.] for i in range(31)],
                      "peak_tilt": 0., "shove": 0, "collision": False, "mode": "trained",
                      "seed": 1, "setup": {"source": "test", "seconds": 3}}

    def test_idle_is_not_a_perfect_driver(self):
        row = score(self.still, self.ref)
        self.assertFalse(row["passed"])
        self.assertFalse(row["started"])
        self.assertIsNone(row["lap_s"])
        self.assertIsNone(row["mean_mps"])

    def test_incomplete_experiment_does_not_export_as_zero(self):
        with tempfile.TemporaryDirectory() as tmp, self.assertRaises(KeyError):
            export(Path(tmp), {}, {"turn": self.ref}, [1], ["clean"], ["a"], {"clean": {}})

    def test_export_preserves_axes_and_missing_values(self):
        runs = {("turn", seed, "clean", driver):
                dict(self.still, seed=seed, collision=(seed == 2 and driver == "b"))
                for driver in ("a", "b") for seed in (2, 1)}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            export(path, runs, {"turn": self.ref}, [2, 1], ["clean"], ["a", "b"], {"clean": {}})
            with np.load(path/"visibility.npz", allow_pickle=False) as data:
                scores = data["scores"]
                self.assertEqual(scores.shape, (2, 1, 2, 1, len(METRICS)))
                self.assertEqual(list(data["seed"]), [2, 1])
                self.assertEqual(scores[1, 0, 0, 0, METRICS.index("collision")], 1.)
                self.assertEqual(scores[..., METRICS.index("collision")].sum(), 1.)
                self.assertTrue(np.isnan(scores[..., METRICS.index("lap_s")]).all())
            with (path/"results.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 4)
            self.assertEqual(rows[2]["collision"], "True")
            self.assertEqual(rows[2]["mean_mps"], "")
