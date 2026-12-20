"""Test the actual one-driver scene, its sensor path and PyTorch export without torch."""
import json
import math
from pathlib import Path
import random
import runpy
import unittest

from graph_algebra import Graph
from slalom_teacher import teacher_drive

ROOT = Path(__file__).resolve().parents[1]
BRAIN = ROOT / "examples/scenes/two_wheels_brain.kscene.graph"
WORKER = runpy.run_path(str(ROOT / "clients/python/kinetica/node_worker.py"))


class TransformerTests(unittest.TestCase):
    def setUp(self):
        self.driver = runpy.run_path(str(BRAIN / "brain.py"))

    def test_teacher_has_no_checkpoint_or_neural_frame(self):
        code = runpy.run_path(str(BRAIN/"brain.py"),init_globals={"DRIVE_POLICY":teacher_drive})
        self.assertNotIn("MODEL", code)
        clear = [0.]*36
        self.assertAlmostEqual(teacher_drive(clear, [0,1,0,0])[0], .96*.43/.55)
        self.assertAlmostEqual(teacher_drive(clear, [0,-.2,0,1])[0], -.96*.13*1.2/.55)
        self.assertAlmostEqual(teacher_drive(clear, [1,1,0,0])[1], .85/.92)
        self.assertLess(teacher_drive([1.]+clear[1:], [0,1,0,0])[0], .96*.43/.55)
        step = code["compute"]
        stick = step(0.,0.,(2.,1.,0.),dict(sample_ns=1,ranges=[]),(1.,0.,0.,0.),0.,0.,dt=1/60)
        self.assertGreater(stick.throttle,.5)
        self.assertIsNone(step.__globals__["kinetica_frame"])

    def test_same_lidar_tokens_after_adding_map_and_yaw(self):
        state = [0.,1.,0.,1.]
        model = self.driver["MODEL"]
        layers, attn = self.driver["infer"]([0.]*36, state)
        self.assertEqual(len(attn), 12)
        self.assertEqual(len(model["embed"][0][0]), 9)
        self.assertEqual(list(map(len,layers)), [16,32,16,2])

    def test_heading_correction_reaches_driver_and_discards_distorted_map(self):
        call = self.driver["compute"]
        yaw = math.radians(-143)
        q = (math.cos(yaw/2),0.,-math.sin(yaw/2),0.)
        args = (0.,0.,(2.,0.,0.),dict(sample_ns=1,ranges=[]),q,0.)
        self.assertEqual(call(*args,0.,dt=1/60).throttle,0.)
        old = call.__globals__["driver"]
        stick = call(*args,-yaw,dt=1/60)
        self.assertIsNot(old,call.__globals__["driver"])
        self.assertGreater(stick.throttle,.5)
        self.assertEqual(stick.turn,0.)

    def test_35_minute_rest_then_pivot(self):
        loc = runpy.run_path(str(BRAIN/"localize.py"))
        ekf = loc["Localizer"]((0.,0.,0.),0.,0.)
        dt = 1/60
        for i in range(1,2100*60+1):
            yaw = math.radians(-143)*i*dt/2100
            ekf.constrain_rest(yaw, 0, 0, dt)
        self.assertLess(abs(yaw+ekf.state[2]), .002)
        before = ekf.state[2]
        for i in range(60):
            ekf.constrain_rest(yaw+.01*i, -6*i, 6*i, dt)
        self.assertEqual(before,ekf.state[2])

    def test_gnss_reacquires_large_heading_error_even_in_reverse(self):
        loc = runpy.run_path(str(BRAIN/"localize.py"))
        for direction in [-1,1]:
            yaw = math.radians(-143.)
            ekf = loc["Localizer"]((0.,.3,0.),yaw,0.)
            for i in range(1,121):
                x = direction*.01*i
                ekf.predict(yaw,-x/.3,1/30)
                ekf.update((x,0.))
            self.assertAlmostEqual(ekf.state[2],-yaw,delta=.01)
            self.assertAlmostEqual(ekf.state[0],x,delta=.03)

    def test_correlated_gnss_wander_does_not_teleport_stationary_axle(self):
        loc = runpy.run_path(str(BRAIN/"localize.py"))
        rho = math.exp(-1/30)
        for cep in (.03, .20, .50):
            ekf = loc["Localizer"]((0.,.3,0.),0.,0.)
            rng = random.Random(315)
            fix = (0.,0.)
            raw, filtered = [], []
            for i in range(900):
                ekf.predict(0.,0.,1/30)
                fix = tuple(rho*a + math.sqrt(1-rho*rho)*cep/1.1774*rng.gauss(0,1) for a in fix)
                ekf.update(fix)
                if i >= 150:
                    raw.append(math.hypot(*fix)**2)
                    filtered.append(math.hypot(*ekf.state[:2])**2)
            self.assertLess(sum(filtered), .5*sum(raw))
            self.assertAlmostEqual(ekf.state[2], 0.)

    def test_one_large_gnss_outlier_and_duplicates_do_not_reset_pose(self):
        loc = runpy.run_path(str(BRAIN/"localize.py"))
        ekf = loc["Localizer"]((0.,.3,0.),0.,0.)
        for i in range(30):
            ekf.predict(0.,0.,1/30)
            ekf.update((.001*(1+i%2), 0.))
        for _ in range(10):
            ekf.predict(0.,0.,1/60)
            ekf.update((2., 0.))
        self.assertLess(abs(ekf.state[0]),.005)
        self.assertEqual(ekf.bad_fixes, 1)

    def test_history_only_counts_new_scans_and_expires_gaps(self):
        memory = runpy.run_path(str(BRAIN/"lidar_history.py"))["Window"](6)
        def push(t):
            return memory.push(dict(sample_ns=t,ranges=[-1.]*360),(1.,0.,0.,0.),0.,0.)
        self.assertIsNone(push(-1))
        for i in range(9):
            t = i*181818182
            self.assertEqual(len(push(t)),min(i+1,6))
            self.assertIsNone(push(t))
            self.assertIsNone(push(t-1))
        self.assertEqual(len(push(t+600000000)),1)

    def test_reproject_static_obstacle_into_moving_axle_frame(self):
        history = runpy.run_path(str(BRAIN/"lidar_history.py"))
        memory = history["Window"](6)
        scan = dict(sample_ns=1,ranges=[-1.]*360)
        scan["ranges"][180] = 1.105
        q = (1.,0.,0.,0.)
        self.assertEqual(memory.push(scan,q,0.,0.)[0][1], self.driver["scan_ring"](scan,q))
        s = math.sqrt(.5)
        prev = memory.push(dict(sample_ns=181818183,ranges=[-1.]*360),(s,0.,-s,0.),.2,0.)[1][1]
        self.assertAlmostEqual(prev[27], .8)
        self.assertAlmostEqual(sum(prev), .8)

    def test_close_hits_take_priority_over_empty_history(self):
        history = runpy.run_path(str(BRAIN/"lidar_history.py"))
        filt = history["LidarHistory"](dict(width=6,weights=[0.]*10,guard=True))
        q = (1.,0.,0.,0.)
        scan = dict(sample_ns=0,ranges=[-1.]*360)
        for i in range(5):
            scan["sample_ns"] = i*180000000
            self.assertEqual(max(filt.step(scan,q,0.,0.)),0.)
        scan["sample_ns"] += 180000000
        scan["ranges"][180] = .805
        self.assertEqual(max(history["fresh_support"](scan,q,0.,0.)),0.)
        scan["ranges"][179:182] = [.805]*3
        self.assertAlmostEqual(filt.step(scan,q,0.,0.)[0],1-.7/4)

    def test_optional_history_resets_on_simulation_stop(self):
        path = str(BRAIN/"brain.py")
        self.assertIsNone(self.driver["driver"].history)
        code = runpy.run_path(path,init_globals={"LIDAR_HISTORY":[6,[0.]*10,1]})
        call = code["compute"]
        args = (0.,0.,(2.,1.,0.),{"sample_ns":1,"ranges":[-1.]*360},(1.,0.,0.,0.),0.,0.)
        call(*args,dt=1/60)
        self.assertEqual(len(call.__globals__["driver"].history.window.frames),1)
        call(*args,dt=0.)
        self.assertFalse(call.__globals__["driver"].history.window.frames)

    def test_one_controller_two_real_wires(self):
        graph = json.loads(Path(str(BRAIN)+".json").read_text())
        Graph.read(graph)
        networks = []
        for n in graph["nodes"]:
            self.assertNotEqual(n["type"], "gamepad")
            if n["type"] != "code":
                continue
            spec = WORKER["signature"]((BRAIN/n["file"]).read_text())
            self.assertEqual(spec["names"], n["inputs"])
            self.assertEqual(spec["channels"], n["channels"])
            self.assertEqual(spec["outputs"], n["outputs"])
            self.assertEqual(spec["returns"], n["returns"])
            if spec.get("layers"):
                networks.append(n["id"])
        self.assertEqual(networks, [17])
        self.assertEqual([(w["out"],w["to"],w["in"]) for w in graph["wires"] if w["from"] == 17],
                         [(0,4,0), (1,4,1)])
        self.assertEqual({w["from"] for w in graph["wires"] if w["to"] == 17}, {1,16,22,24,26})
        self.assertIn({"from":26,"out":2,"to":17,"in":6}, graph["wires"])

    def test_attention_matches_torch(self):
        ring, state, expected = self.driver["MODEL"]["check"]
        layers, attention = self.driver["infer"](ring, state)
        self.assertEqual(tuple(map(len,layers)), self.driver["KINETICA_LAYERS"])
        for actual, target in zip(layers[-1],expected):
            self.assertAlmostEqual(actual,target,places=5)
        self.assertEqual(len(attention),12)
        for row in attention:
            self.assertEqual(len(row),12)
            self.assertGreaterEqual(min(row),0)
            self.assertAlmostEqual(sum(row),1.)
        # The first validation example is an open floor. Add a return in front.
        clear = self.driver["infer"]([0.]*36, state)
        wall = self.driver["infer"]([.95]+[0.]*35, state)
        self.assertNotEqual(clear[1],wall[1])
        self.assertNotEqual(clear[0][-1],wall[0][-1])
        frame = WORKER["network_frame"](list(map(len,layers)), dict(layers=layers,attention=attention))
        self.assertEqual(frame["attention"],attention)
        for invalid in ([[1]], [[1,0],[0]], [[1,0],[1,1]], [[-1,2],[0,1]], [[math.nan,0],[0,1]]):
            self.assertIsNone(WORKER["network_frame"]([1,1],dict(layers=[[0],[1]],attention=invalid)))

    def test_all_links_reconstruct_the_actual_head(self):
        sizes = self.driver["KINETICA_LAYERS"]
        meta = WORKER["network_metadata"](sizes, self.driver)
        self.assertEqual(sum(len(row) for w in meta["weights"] for row in w), 1056)
        ring, state, _ = self.driver["MODEL"]["check"]
        values, _ = self.driver["infer"](ring, state)
        for k, weights in enumerate(meta["weights"]):
            bias = self.driver["MODEL"]["layers"][k][1]
            for j, row in enumerate(weights):
                v = sum(x*w for x,w in zip(values[k], row))
                self.assertAlmostEqual(math.tanh(v+bias[j]), values[k+1][j])
        for bad in ([], [[[math.inf]]], [[[1,2]]], [[[True]]], None):
            self.assertNotIn("weights", WORKER["network_metadata"]([1,1], {"KINETICA_WEIGHTS":bad}))
        self.assertNotIn("weights", WORKER["network_metadata"]([128,128], {"KINETICA_WEIGHTS":[[[1.]*128]*128]}))

    def test_ablations_replace_all_parameters_and_restore_checkpoint(self):
        spec = WORKER["signature"]((BRAIN/"brain.py").read_text())
        self.assertTrue(spec["weight_test"])
        checkpoint = (BRAIN/"model.json").read_bytes()
        def load(mode):
            return runpy.run_path(str(BRAIN/"brain.py"), init_globals={"KINETICA_WEIGHT_MODE":mode})
        zero, random, trained = map(load, ("zero","random","trained"))
        self.assertEqual((BRAIN/"model.json").read_bytes(), checkpoint)
        self.assertEqual(len({x["KINETICA_WEIGHT_ID"] for x in (zero,random,trained)}), 3)
        self.assertEqual(random["MODEL"], load("random")["MODEL"])
        self.assertEqual(trained["MODEL"], self.driver["MODEL"])
        for key in ("embed","qkv","projection","expand","contract","readout","layers"):
            self.assertNotEqual(random["MODEL"][key], trained["MODEL"][key])
            parts = zero["MODEL"][key] if key == "layers" else [zero["MODEL"][key]]
            for w, b in parts:
                self.assertFalse(any(b) or any(any(row) for row in w))
        ring, state, _ = trained["MODEL"]["check"]
        values, attn = zero["infer"](ring, state)
        self.assertEqual(values[-1], [0.,0.])
        self.assertEqual(attn, [[1/12]*12]*12)
        self.assertNotEqual(random["infer"](ring,state)[0][-1], trained["infer"](ring,state)[0][-1])

    def test_steering_reverse_hold_and_stale_lidar(self):
        def command(x,z,dt=1/60):
            return self.driver["compute"](0.,0.,(x,1.,z),{"sample_ns": 1, "ranges":[-1.]*360},
                                          (1.,0.,0.,0.),0.,0.,dt=dt)
        self.assertGreater(command(2.,0.).throttle,.4)
        self.assertGreater(command(0.,2.).turn,.5)
        self.assertLess(command(0.,-2.).turn,-.5)
        self.assertLess(command(-.15,0.).throttle,-.05)
        self.assertEqual(command(0.,0.),(0.,0.))
        for _ in range(40):
            last = command(2.,0.)
        self.assertEqual(last,(0.,0.))
        self.assertEqual(command(2.,0.,dt=0.),(0.,0.))
