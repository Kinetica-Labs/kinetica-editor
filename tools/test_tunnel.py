"""Check the exported tunnel pilot, its causal memory and the inspector packet."""
import json
import math
import runpy
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PILOT = ROOT/"examples/scenes/two_wheels_tunnel.kscene.graph"
WORKER = runpy.run_path(str(ROOT/"clients/python/kinetica/node_worker.py"))


class TunnelTests(unittest.TestCase):
    def setUp(self):
        self.driver = runpy.run_path(str(PILOT/"pilot.py"))
        self.step = self.driver["compute"]
        self.encoder = self.driver["encoder"]

    def scan(self, stamp, n=61):
        return self.step({"sample_ns": stamp, "ranges": [.8]*n},
                         (1.,0.,0.,0.),.4,dt=1/60)

    def test_inspector_and_drive_use_the_same_forward_pass(self):
        for stamp in range(7):
            stick = self.scan(stamp)
        sizes = self.driver["KINETICA_LAYERS"]
        frame = WORKER["network_frame"](sizes,self.step.__globals__["kinetica_frame"])
        self.assertEqual(frame["layers"][-1], list(stick))
        self.assertEqual([(len(m),len(m[0])) for _,m in frame["stages"]],
                         [(2,61),(8,31),(8,16),(1,32),(5,32),(1,4)])
        self.assertLess(len(json.dumps(frame)), 64000)
        self.assertEqual(frame["stages"][0][1][0][0], -.2)
        self.assertEqual(frame["stages"][0][1][1][0], 1.)
        self.assertEqual(frame["kernels"], [[5,2,2],[5,2,2]])
        for invalid in ([[2,2,0]], [[5,0,2]], [[1.2,1,0]], [None]):
            checked = WORKER["network_frame"](sizes,dict(frame,kernels=invalid))
            self.assertNotIn("kernels",checked)
            self.assertIn("stages",checked)

    def test_no_repeated_scan_in_memory_and_stop_on_timeout(self):
        self.scan(1)
        self.scan(1)
        self.assertEqual(len(self.encoder.history),1)
        for stamp in range(2,36):
            stick = self.scan(stamp,60)
        self.assertEqual(tuple(stick), (0.,0.))
        self.assertFalse(self.encoder.history)
        self.assertIsNone(self.step.__globals__["kinetica_frame"])
        self.scan(36)
        self.assertEqual(len(self.encoder.history),1)

    def test_zero_head_no_drive(self):
        pilot = runpy.run_path(str(PILOT/"pilot.py"), init_globals={"KINETICA_WEIGHT_MODE":"zero"})
        self.assertEqual(tuple(pilot["compute"]({"sample_ns": 1,"ranges": [.8]*61},
                                                (1.,0.,0.,0.),.4,dt=1/60)), (0.,0.))

    def test_last_scan_only_steers_until_the_robot_stops(self):
        for stamp in range(1, 6):
            self.scan(stamp)
        state = self.step.__globals__
        self.assertEqual(len(state["forecast"]), 5)
        # A known arc makes the sign of the expected corrective yaw unambiguous.
        state["forecast"] = [0., .12, .24, .36, .48]
        for _ in range(20):
            stick = self.scan(5)
        self.assertEqual(stick.throttle, 0.)
        self.assertGreater(stick.turn, 0.)
        self.assertIsNone(state["kinetica_frame"])
        for _ in range(90):
            stick = self.scan(5)
        self.assertEqual(tuple(stick), (0., 0.))
        self.assertFalse(self.encoder.history)
        self.assertIsNone(state["forecast"])
        self.scan(6)
        self.assertEqual(len(self.encoder.history), 1)
        self.assertEqual(state["travel"], 0.)
        self.assertEqual(state["rotation"], 0.)

    def test_preview_uses_heading_feedback_and_measured_distance(self):
        turn = self.driver["coast_turn"]
        self.assertGreater(turn([0., .15, .30, .45, .60], .3, .15, .5), 0.)
        self.assertLess(turn([0., .15, .30, .45, .60], .3, .35, .5), 0.)
        self.assertGreater(turn([0., .15, .30, .45, .60], .9, .35, .5), 0.)
        self.assertEqual(turn([0.]*5, .2, -3., 1.), 1.)
        for stamp in range(1, 6):
            self.scan(stamp)
        for _ in range(45):
            stick = self.step({"sample_ns": 5, "ranges": [.8]*61}, (1.,0.,0.,0.), 1.8, dt=1/60)
        self.assertEqual(tuple(stick), (0., 0.))
        self.assertIsNone(self.step.__globals__["forecast"])

    def test_lost_scan_cannot_drive_on_invalid_imu_or_zero_weights(self):
        for stamp in range(1, 6):
            self.scan(stamp)
        scan = {"sample_ns": 5, "ranges": [.8]*61}
        self.assertEqual(tuple(self.step(scan, (0.,0.,0.,0.), .4, dt=1/60)), (0., 0.))
        self.assertIsNone(self.step.__globals__["forecast"])
        zero = runpy.run_path(str(PILOT/"pilot.py"), init_globals={"KINETICA_WEIGHT_MODE":"zero"})
        for i in range(60):
            scan["sample_ns"] = min(i, 5)
            stick = zero["compute"](scan, (1.,0.,0.,0.), .4, dt=1/60)
            self.assertEqual(tuple(stick), (0., 0.))

    def test_malformed_diagnostic_maps_cannot_break_the_dense_frame(self):
        frame = {"layers": [[0],[1]], "label": ""}
        for bad in ([("x",[[1],[1,2]])], [("x",[[math.inf]])], [("x",[[1]*100]*9)],
                    [("x",[])], [("x",[[1]])]*9, ["x"], False):
            self.assertEqual(WORKER["network_frame"]([1,1], dict(frame,stages=bad)), frame)

    def test_torch_export_parity(self):
        try:
            import torch
        except ImportError:
            self.skipTest("Optional training dependency torch is absent")
        from train_tunnel import Encoder, generate
        data = json.loads((PILOT/"encoder.json").read_text())
        model = Encoder()
        model.load_state_dict({name:torch.tensor(w) for name,w in data["state"].items()})
        with torch.no_grad(), torch.random.fork_rng(devices=[]):
            torch.manual_seed(117)
            scans, motion, _ = generate(3)
            target = model(scans,motion)
            for i in range(3):
                self.encoder.history.clear()
                for j in range(scans.shape[1]):
                    self.encoder.step(scans[i,j].tolist(),motion[i,j].tolist())
                    out = self.encoder.stages[-1][1][0]
                    torch.testing.assert_close(torch.tensor(out),target[i,j],atol=2e-5,rtol=1e-5)
