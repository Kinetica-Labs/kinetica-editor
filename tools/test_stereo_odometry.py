"""Check stereo support masks, causal inputs and independent odometry labels."""
import unittest

try:
    import numpy as np
    import cv2  # noqa: F401
except ImportError as exc:
    raise unittest.SkipTest("Requires NumPy and OpenCV") from exc

from collect_stereo_odometry import consistent, image_features, increment


class Mask(unittest.TestCase):
    def test_round_trip_including_bounds_and_occlusion(self):
        left = np.full((2, 32), 4*16, np.int16)
        right = left.copy()
        right[0, 3] = 6*16
        right[0, 4] = 5*16
        right[0, 5] = -16
        checked = consistent(left, right)
        self.assertFalse(checked[:, :4].any())
        self.assertEqual(list(checked[0, 7:10]), [0, 64, 0])
        np.testing.assert_array_equal(checked[1, 4:], left[1, 4:])

    def test_one_quarter_support_preserves_measured_depth(self):
        disp = np.zeros((256, 512), np.int16)
        disp[:8, :8] = 10*16
        disp[16:32, :16] = 10*16
        depth, support = image_features(disp, 200., .10)
        self.assertAlmostEqual(depth[0, 0], .35/2., places=5)
        self.assertAlmostEqual(depth[0, 0], depth[1, 0], places=5)
        self.assertEqual((support[0, 0], support[1, 0]), (.25, 1.))
        self.assertEqual((depth[0, 1], support[0, 1]), (0., 0.))

    def test_local_frame_and_wrap(self):
        delta = increment((3., 7., np.pi-.01), (2., 7., -np.pi+.01))
        np.testing.assert_allclose(delta, [np.cos(.01), np.sin(.01), .02], atol=1e-6)


class Estimation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import torch
            import train_stereo_odometry as study
        except ImportError as exc:
            raise unittest.SkipTest("Requires PyTorch") from exc
        cls.torch, cls.study = torch, study

    def batch(self, rigs=1):
        t = self.torch
        return self.study.Observations(t.ones(2, 40, rigs, 2, 16, 32),
                                       t.ones(2, 40, rigs, 4), t.full((2, 40, 5), .02))

    def test_holes_do_not_invent_a_depth_edge(self):
        images = self.batch().images
        images[:, :, :, 0] *= self.torch.linspace(.1, .7, 32)
        images[..., 8:12] = 0.
        channels = self.study.geometry(images)
        self.assertLess(float(channels[:, :, :, 4].abs().max()), 1.e-5)
        self.assertEqual(float(channels[:, :, :, 2, :, 7:12].abs().max()), 0.)
        images[..., 20:] *= .5
        self.assertGreater(float(self.study.geometry(images)[:, :, :, 4].abs().max()), .5)

    def test_blindness_masks_motion_including_recovery(self):
        for rigs in (1, 2):
            with self.subTest(rigs=rigs):
                self.check_blackout(rigs)

    def check_blackout(self, rigs):
        clean = self.batch(rigs)
        damaged = self.study.perturb(clean, "blind", 123)
        self.assertTrue(clean.visual.all())
        for row in range(2):
            for rig, length in enumerate((12, 7)[:rigs]):
                lost = damaged.images[row, :, rig, 1, 0, 0] == 0
                self.assertEqual(int(lost.sum()), length)
                motion = damaged.visual[row, :, rig]
                self.assertFalse(motion[lost].any())
                self.assertFalse(motion[lost.nonzero()[-1]+1].any())
            self.assertTrue((damaged.observed[row] == clean.observed[row]).all())

    def test_future_images_cannot_change_the_past(self):
        t, study = self.torch, self.study
        batch = self.batch()
        with t.no_grad():
            model = study.Corrector(True, True).eval()
            t.testing.assert_close(model(batch), batch.observed[..., :3])
            model.head.weight.normal_()
            result = model(batch)
            batch.images[:, 20:] = 0.
            batch.visual[:, 20:] = 0.
            t.testing.assert_close(model(batch)[:, :20], result[:, :20])
            self.assertFalse(t.equal(model(batch)[:, 25:], result[:, 25:]))

    def test_heading_applies_to_next_step(self):
        delta = self.torch.tensor([[[1., 0., np.pi/2], [1., 0., 0.]]])
        np.testing.assert_allclose(self.study.positions(delta).numpy(), [[[1., 0.], [1., 1.]]], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
