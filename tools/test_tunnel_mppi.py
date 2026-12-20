"""Verify the tunnel teacher, mirrored controls and the boundary of privileged labels."""

import math
import unittest

from tunnel_mppi import BANK, HORIZON, proposals, tunnel_command


class TunnelTeacherTests(unittest.TestCase):
    def test_fixed_bank_and_history_independence(self):
        self.assertEqual(BANK, tuple(proposals()))
        self.assertTrue(all(len(seq) == HORIZON for seq in BANK))
        expected = tunnel_command(0.075, -0.08, 0.35, 0.93, 0.1)
        for sign in (-1.0, 1.0):
            tunnel_command(sign * 0.22, sign * 0.15, -sign, 0.25, sign * 0.91)
            self.assertEqual(expected, tunnel_command(0.075, -0.08, 0.35, 0.93, 0.1))

    def test_mirror_limits_and_correction(self):
        self.assertEqual(tunnel_command(0.0, 0.0, 0.0, 0.85, 0.0)[1], 0.0)
        self.assertLess(tunnel_command(0.1, 0.0, 0.0, 0.85, 0.0)[1], 0.0)
        self.assertLess(tunnel_command(0.0, 0.1, 0.0, 0.85, 0.0)[1], 0.0)
        self.assertGreater(tunnel_command(0.0, 0.0, 0.65, 0.85, 0.0)[1], 0.0)
        for d, a, k, v, w in (
            (0.07, 0.1, -0.15, 0.9, 0.1),
            (0.23, 0.38, 1.0, 1.2, -1.3),
            (0.05, -0.08, 0.6, 0.7, -0.5),
        ):
            forward, turn = tunnel_command(d, a, k, v, w)
            self.assertTrue(0 <= forward <= 1 and abs(turn) <= 1)
            self.assertEqual((forward, -turn), tunnel_command(-d, -a, -k, v, -w))
        self.assertEqual(tunnel_command(0.0, math.nan, 0.0, 0.0, 0.0), (0.0, 0.0))

    def test_only_labels_receive_the_privileged_pose(self):
        try:
            from distill_tunnel_mppi import TRAINING, Course, relabel
            from eval_tunnel import CASES
        except ModuleNotFoundError as error:
            if error.name not in ("torch", "numpy", "scipy"):
                raise
            self.skipTest(str(error))
        self.assertTrue({c[0] for c in TRAINING}.isdisjoint(c[1] for c in CASES))
        course = Course()
        x, z, *_ = course.sample(0.0)
        features = [0.02, 0.0, 1.0, 0.1, 0.1, 0.75, 0.0]

        def example(offset):
            run = {"track": [[0.0, x, z + offset, 0.0]], "observations": [[0, features]]}
            return relabel(run, course)[0]

        a, b = example(0.1), example(-0.1)
        self.assertEqual(a[0], b[0])
        self.assertEqual(a[0], features)
        self.assertLess(a[1][1], b[1][1])

    def test_student_telemetry_and_rollout_gradients(self):
        try:
            import torch
            from distill_tunnel_mppi import check_actions, network, rollout
        except ModuleNotFoundError as error:
            if error.name not in ("torch", "numpy", "scipy"):
                raise
            self.skipTest(str(error))
        with torch.random.fork_rng(devices=[]):
            torch.manual_seed(173)
            net = network()
            x = [0.07, 0.0, 1.0, 0.1, 0.1, 0.7, 0.02]
            axes = net(torch.tensor(x)).tolist()
            run = {"controller": "mlp", "observations": [[0, x]], "track": [[0, 0, 0, 0, *axes]]}
            check_actions(run, net)
            run["track"][0][4] += 0.01
            with self.assertRaises(ValueError):
                check_actions(run, net)
            rollout(net, 8, 8, 1.0, True, tunnel=True).backward()
            for p in net.parameters():
                self.assertTrue(torch.isfinite(p.grad).all())
                self.assertGreater(p.grad.abs().max().item(), 0.0)
