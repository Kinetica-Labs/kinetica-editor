"""``ke.Scene()`` against the real program build/kinetica-core, with no window: a falling box's height, the errors a
script meets where they happen, a world restarted by an edit, relative paths, the child's life and death, that
nothing but answers ever goes to the program's stdout, and the invariants of the robot's roles (constitution,
articles 17-19): a sensor does not change the world, a composition is its parts."""
import gc
import json
import os
import shutil
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "clients", "python"))
import kinetica as ke  # noqa: E402
from kinetica.client import OperationError  # noqa: E402
from kinetica.core import Core, find_core  # noqa: E402


def built():
    try:
        return bool(find_core())
    except FileNotFoundError:
        return False


def height(scene, body):
    return scene.measure(objects=[body])[f"{body.id}/height"]


def falling(scene):
    box = scene.add("box", position=(0, 1, 0), role="rigid")
    scene.run(1.0)
    return box


@unittest.skipUnless(built(), "build/kinetica-core is not built; run: cmake --build build --target kinetica-core")
class SceneCore(unittest.TestCase):
    def test_independent_emitters(self):
        with ke.Scene() as scene:
            left, right = scene.add("box"), scene.add("box")
            self.assertIsNone(left.emission)
            left.emission_color = (1, 0.5, 0)
            right.emission = 2
            left.emission = 0
            self.assertEqual(left.emission_color, (1, 0.5, 0))
            self.assertEqual(left.emission, 0)
            self.assertEqual(right.emission, 2)
            left.emission = None
            self.assertIsNone(left.emission_color)
            self.assertEqual(right.emission_color, (1, 1, 1))

    def test_hello(self):
        with ke.Scene() as scene:
            self.assertAlmostEqual(height(scene, falling(scene)), 0.10, delta=0.02)  # a 0.2 m cube on the floor, whose top is y = 0

    def test_the_agent_guides_batches_run_as_written(self):
        """The scene_batch examples a model is given (docs/agent/graph.md, docs/agent/arm.md) build what they say, verbatim;
        the arm's panel moves its effector."""
        for path in ("agent/graph.md", "agent/arm.md"):
            with open(os.path.join(ROOT, "docs", path), encoding="utf-8") as f:
                text = f.read()
            batch = json.loads(text.split("```json", 1)[1].split("```", 1)[0])
            with ke.Scene() as scene:
                done = scene.ed.scene_batch(**batch)
                self.assertTrue(all(r.get("ok", True) for r in done["results"]), path)
                if path == "agent/arm.md":
                    link = done["results"][3]["id"]
                    scene.ed.sim_step(frames=30)
                    x = scene.measure(objects=[link])[f"{link}/centre x"]
                    scene.ed.controller_input(values={"move": [1, 0]})
                    scene.ed.sim_step(frames=90)
                    self.assertGreater(scene.measure(objects=[link])[f"{link}/centre x"] - x, 0.1)

    def test_errors_name_the_cause(self):
        with ke.Scene() as scene:
            for call, words in ((lambda: scene.editor.selection, "kinetica-core"),
                                (lambda: scene.open("nope.kscene"), "нет файла"),
                                (lambda: scene.ed.scene_list(bogus=1), "нет поля"),
                                (lambda: scene.ed.sim_play(), "нет операции")):
                with self.assertRaises(OperationError) as caught:
                    call()
                self.assertIn(words, str(caught.exception))
            self.assertEqual(scene.ed.scene_list()["objects"][0]["id"], 1)

    def test_an_edit_restarts_the_world(self):
        with ke.Scene() as scene:
            falling(scene)
            answer = scene.ed.scene_add(shape="box")
            self.assertTrue(answer["play_stopped"])
            self.assertEqual(scene.ed.sim_state()["mode"], "edit")

    def test_lidar_reads_its_rays(self):
        """A lidar on a cart's front: one beam reads the wall ahead; its pattern set to a ring of 4, four distances."""
        with ke.Scene() as scene:
            cart = scene.add("box", position=(0, 0.25, 0), size=(0.5, 0.5, 0.5), role="rigid")
            scene.add("box", position=(3, 0.5, 0), size=(0.2, 1, 6), role="collider")
            lidar = cart.add_lidar(face="+x")
            self.assertIsInstance(lidar, ke.Lidar)
            lidar.set_spec(rays_h=1, fov_h_deg=0, rays_v=1, fov_v_deg=0)
            lidar.noise = False
            scene.step(12)
            self.assertEqual(len(lidar.ranges), 1)
            self.assertAlmostEqual(lidar.ranges[0], 2.65, places=2)  # the wall's face at 2.9, the lidar on the cart's at 0.25
            lidar.set_spec(rays_h=4, fov_h_deg=360)
            scene.step(12)
            self.assertEqual(len(lidar.ranges), 4)

    def test_a_9_axis_imu_reads_the_earths_field(self):
        """An ICM-20948 flat on a box (its z up): its magnetometer reads the field 46 µT down along its z, 20 µT across;
        the box turned 90 degrees about up, the 20 µT turn 90 degrees in its x-y and the down part stays. A 6-axis
        MPU-6050 reads no field at all."""
        with ke.Scene() as scene:
            box = scene.add("box", position=(0, 0.1, 0), size=(0.2, 0.2, 0.2), role="collider")
            imu = box.add_imu(model="ICM-20948")
            six = box.add_imu(face="+x", model="MPU-6050")
            imu.noise = False
            scene.step(12)
            before = imu.mag
            self.assertIsNone(six.mag)
            box.rotation = (0, 90, 0)
            scene.step(12)
            after = imu.mag
        step = 0.15e-6
        for m in (before, after):
            self.assertAlmostEqual(m[2], -46e-6, delta=step)
            self.assertAlmostEqual((m[0] ** 2 + m[1] ** 2) ** 0.5, 20e-6, delta=step)
        cross = before[0] * after[1] - before[1] * after[0]  # sin of the turn times 20 µT squared
        dot = before[0] * after[0] + before[1] * after[1]
        self.assertAlmostEqual(abs(cross), 400e-12, delta=10e-12)
        self.assertAlmostEqual(dot, 0, delta=10e-12)

    def test_a_barometer_reads_its_height(self):
        """An ideal MS5611 on a box: at 0.1 m it reads the standard atmosphere, 101324 Pa; the box lifted 10 m, about 120 Pa less
        (ISA: -12.0 Pa a metre near the ground)."""
        with ke.Scene() as scene:
            box = scene.add("box", position=(0, 0.1, 0), size=(0.2, 0.2, 0.2), role="collider")
            baro = box.add_barometer(model="MS5611")
            self.assertIsInstance(baro, ke.Barometer)
            baro.noise = False
            scene.step(12)
            low = baro.pressure
            box.position = (0, 10.1, 0)
            scene.step(12)
            high = baro.pressure
        self.assertAlmostEqual(low, 101325 - 12.01 * 0.2, delta=0.1)  # the barometer on top of the box, at 0.2 m
        self.assertAlmostEqual(low - high, 120.0, delta=0.5)

    def test_a_gnss_fix_comes_after_its_first_fix_time(self):
        """An ideal ZED-F9P on a box 1 km north: no fix for its 0.5 s, then the box top's place and the patch's latitude -
        1000 m north of 50.4501 N is 1000 / 111237.7 of a degree more."""
        with ke.Scene() as scene:
            box = scene.add("box", position=(1000, 0.1, 0), size=(0.2, 0.2, 0.2), role="collider", fixed=True)
            gnss = box.add_gnss(model="ZED-F9P")
            self.assertIsInstance(gnss, ke.Gnss)
            gnss.noise = False
            gnss.set_spec(ttff_s=0.5)
            scene.step(12)
            self.assertIsNone(gnss.position)
            self.assertIn("no fix yet", gnss.problem)
            scene.step(30)
            self.assertEqual(gnss.problem, "")
            self.assertAlmostEqual(gnss.position[0], 1000, delta=0.01)
            self.assertAlmostEqual(gnss.alt, 0.2, delta=0.01)
            self.assertAlmostEqual(gnss.lat, 50.4501 + 1000 / 111237.7, delta=2e-7)
            self.assertAlmostEqual(gnss.lon, 30.5234, delta=1e-9)

    def test_a_quiet_step(self):
        """sim_step state false: the time, the frame and the frames stepped - none of the live state."""
        with ke.Scene() as scene:
            falling(scene)
            before = scene.ed.sim_state()["frame"]
            quiet = scene.ed.sim_step(frames=3, state=False)
            self.assertEqual(sorted(k for k in quiet if k != "ok"), ["cancelled", "completed_frames", "frame", "requested_frames", "time"])
            self.assertEqual((quiet["frame"] - before, quiet["completed_frames"]), (3, 3))
            self.assertIn("shapes", scene.ed.sim_step(frames=1))

    def test_relative_path_is_the_callers(self):
        here = os.getcwd()
        with tempfile.TemporaryDirectory() as folder:
            try:
                os.chdir(folder)
                with ke.Scene() as scene:
                    scene.save("mine.kscene")
                self.assertTrue(os.path.isfile(os.path.join(folder, "mine.kscene")))
            finally:
                os.chdir(here)

    def test_two_scenes_agree(self):
        with ke.Scene() as one, ke.Scene() as two:
            self.assertEqual(one.measure(objects=[falling(one)]), two.measure(objects=[falling(two)]))

    def test_close_ends_the_child(self):
        scene = ke.Scene()
        proc = scene._client._proc
        scene.close()
        self.assertIsNotNone(proc.poll())
        scene.close()
        with self.assertRaises(ConnectionError):
            scene.ed.scene_list()

    @unittest.skipIf(os.name == "nt", "the parent is killed by a signal")
    def test_parent_death_ends_the_child(self):
        code = textwrap.dedent(f"""
            import os, sys
            sys.path.insert(0, {os.path.join(ROOT, "clients", "python")!r})
            import kinetica as ke
            scene = ke.Scene()
            print(scene._client._proc.pid, flush=True)
            os.kill(os.getpid(), 9)
        """)
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
        pid = int(out.stdout)
        for _ in range(100):
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.05)
        self.fail("the child outlived its parent")

    def test_missing_program(self):
        old = os.environ.get("KE_CORE")
        os.environ["KE_CORE"] = "/nonexistent"
        try:
            with self.assertRaises(FileNotFoundError) as caught:
                ke.Scene()
            self.assertIn("/nonexistent", str(caught.exception))
        finally:
            os.environ.pop("KE_CORE")
            if old is not None:
                os.environ["KE_CORE"] = old

    def test_a_path_is_not_a_connection(self):
        with self.assertRaises(TypeError):
            ke.Scene("x")

    def test_stdout_is_only_the_wire(self):
        core = Core()
        lines = []
        real = core._proc.stdout
        readline = real.readline

        class Tap:
            def readline(self_):
                line = readline()
                lines.append(line)
                return line

            def close(self_):
                real.close()

        core._proc.stdout = Tap()
        scene = ke.Scene(core)
        falling(scene)
        scene.describe()
        scene.close()
        self.assertGreater(len(lines), 3)
        for line in lines:
            self.assertIn("result", json.loads(line))

    def test_a_bad_line_is_answered_and_the_session_goes_on(self):
        core = Core()
        core._proc.stdin.write(b"not json\n")
        core._proc.stdin.flush()
        self.assertIn("не JSON", json.loads(core._proc.stdout.readline())["result"]["error"])
        self.assertTrue(core.call("scene_list")["ok"])
        core.close()

    def test_an_interrupted_call_does_not_break_the_session(self):
        core = Core()
        core.call("scene_list")
        real = core._proc.stdout

        class Break:
            def readline(self_):
                core._proc.stdout = real
                raise KeyboardInterrupt

        core._proc.stdout = Break()
        with self.assertRaises(KeyboardInterrupt):
            core.call("scene_list")
        self.assertTrue(core.call("scene_list")["ok"])
        core.close()

    def test_a_refused_line_names_its_cause(self):
        with ke.Scene() as scene:
            with self.assertRaises(OperationError) as caught:
                scene.add("box", position=(float("nan"), 0, 0))
            self.assertIn("JSON", str(caught.exception))
            self.assertTrue(scene.ed.scene_list()["ok"])

    def test_close_after_the_child_died_is_quiet(self):
        core = Core()
        core._proc.kill()
        core._proc.wait()
        core.close()
        core.close()
        self.assertIsNotNone(core._proc.returncode)
        self.assertFalse(core._drainer.is_alive())

    def test_data_is_found_beside_the_real_program(self):
        exe = find_core()
        with tempfile.TemporaryDirectory() as tmp:
            bundle = os.path.join(tmp, "usr")
            os.makedirs(os.path.join(bundle, "bin"))
            os.symlink(os.path.join(ROOT, "data"), os.path.join(bundle, "data"))
            real = os.path.join(bundle, "bin", "kinetica-core")
            shutil.copy(exe, real)
            os.makedirs(os.path.join(tmp, "links"))
            link = os.path.join(tmp, "links", "kc")
            os.symlink(real, link)
            out = subprocess.run([link], input='{"op": "sensor_models"}\n', capture_output=True, text=True, timeout=30)
            self.assertEqual(out.returncode, 0, out.stderr)
            # The program names the folder by its real path (Windows: the temporary folder's long name, not RUNNER~1).
            files = json.loads(out.stdout.splitlines()[0])["result"]["files"]
            want = os.path.normcase(os.path.join(os.path.realpath(bundle), "data", "sensors"))
            self.assertTrue(files)
            self.assertEqual({os.path.normcase(os.path.dirname(os.path.normpath(f))) for f in files}, {want})

    def test_a_bad_data_dir_is_an_error(self):
        out = subprocess.run([find_core(), "--data-dir", "/nonexistent"], input="", capture_output=True, text=True, timeout=30)
        self.assertEqual(out.returncode, 2)
        self.assertIn("kinetica-core: нет каталога sensors", out.stderr)

    def test_one_step_call_is_cut_at_6000_frames(self):
        with ke.Scene() as scene:
            falling(scene)
            self.assertEqual(scene.step(7000)["completed_frames"], 6000)

    def test_a_pendulum_swings_through_the_pipe(self):
        with ke.Scene() as scene:
            bob = scene.add("sphere", position=(1, 2, 0), role="rigid")
            scene.ed.assembly_joint(a=bob.id, b=0, type="hinge", anchor=[0, 2, 0], axis=[0, 0, 1])
            scene.run(0.5)
            self.assertLess(height(scene, bob), 1.95)

    def test_a_scene_left_open_ends_with_its_script(self):
        code = textwrap.dedent(f"""
            import sys
            sys.path.insert(0, {os.path.join(ROOT, "clients", "python")!r})
            import kinetica as ke
            scene = ke.Scene()
            scene.add("box")
        """)
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60)
        self.assertEqual((out.returncode, out.stderr), (0, ""))

    def test_a_dropped_scene_ends_its_child(self):
        scene = ke.Scene()
        proc = scene._client._proc
        scene.step()
        del scene
        gc.collect()
        self.assertEqual(proc.wait(5), 0)

    def test_the_four_forces_and_their_properties(self):
        with ke.Scene() as scene:
            kinds = [scene.add_force(shape, mode) for shape, mode in (("directional", "impulse"), ("radial", "impulse"),
                                                                       ("directional", "constant"), ("radial", "constant"))]
            self.assertEqual([(f.kind, f.shape, f.mode) for f in kinds], [("force", s, m) for s, m in (
                ("directional", "impulse"), ("radial", "impulse"), ("directional", "constant"), ("radial", "constant"))])
            self.assertEqual([f.strength for f in kinds], [3, 6, 12, -15])  # fields: m/s and m/s^2
            push = kinds[0]
            push.strength, push.falloff, push.start, push.acts_on = 7, "inverse_square", 2.5, "crate"
            self.assertEqual((push.strength, push.falloff, push.start, push.acts_on), (7, "inverse_square", 2.5, "crate"))
            push.tag("blast")
            self.assertEqual((scene.objects.tagged("blast"), scene.objects.tagged("crate")), ([push], []))
            push.acts_on = None
            self.assertEqual(push.acts_on, "")
            aimed = scene.add_force("radial", "constant", at=(0, 1, 0), strength=3, radius=2)
            self.assertEqual((aimed.strength, aimed.radius), (3, 2))

    def test_a_radial_force_needs_its_radius_first(self):
        with ke.Scene() as scene:
            with self.assertRaises(OperationError) as caught:
                scene.add_force("radial", "impulse", radius=0)
            self.assertIn("radius", str(caught.exception))
            push = scene.add_force()
            push.radius = 0  # every body, wherever it stands: a reach a radial force cannot have
            with self.assertRaises(OperationError):
                push.shape = "radial"
            push.radius = 3
            push.shape = "radial"
            self.assertEqual(push.shape, "radial")

    def test_a_typo_is_answered_with_what_it_meant(self):
        with ke.Scene() as scene:
            box = scene.add("box")
            for op, args, said in [("scene_ad", {"shape": "box"}, "может, «scene_add»?"),
                                   ("scene_add", {"shap": "box"}, "нет поля «shap» (может, «shape»?); поля: "),
                                   ("scene_add", {"shape": "boxx"}, "«boxx» не из списка (может, «box»?): box, sphere"),
                                   ("scene_set", {"id": box.id, "line": "rigid", "key": "mas", "values": [1]},
                                    "cannot read 'mas' - did you mean 'mass'? the keys here: auto_collider, density, friction")]:
                with self.assertRaises(ke.OperationError) as caught:
                    getattr(scene.ed, op)(**args)
                self.assertIn(said, str(caught.exception))
            with self.assertRaises(ke.OperationError) as caught:  # nothing near: the line's keys, no guess
                scene.ed.scene_set(id=box.id, line="rigid", key="zzzz", values=[1])
            self.assertNotIn("did you mean", str(caught.exception))

    def test_the_format_tells_its_own_kinds_lines_and_keys(self):
        with ke.Scene() as scene:
            kinds = {k["kind"]: k["parts"] for k in scene.ed.schema_list()["kinds"]}
            self.assertEqual(set(kinds), {"world", "physics", "entity", "group", "array", "light", "force", "camera", "joint", "battery",
                                          "driver", "sensor", "wheel", "controller", "sequence"})
            self.assertIn("rigid", kinds["entity"])
            joint = {p["word"]: p for p in scene.ed.schema_get(kind="joint")["parts"]}
            drive = {k["word"]: k for k in joint["drive"]["keys"]}
            self.assertEqual((drive["target"]["form"], drive["target"]["unit"]), ("number", "rad or m"))
            self.assertIn("tx ty tz rx ry rz", joint["drive"]["lead"])
            rigid = {k["word"]: k.get("unit", "") for p in scene.ed.schema_get(kind="entity")["parts"] if p["word"] == "rigid" for k in p["keys"]}
            self.assertEqual((rigid["mass"], rigid["angular_velocity"]), ("kg", "rad/s"))
            box = scene.add("box")  # what the schema says the reader reads, scene_set writes and scene_get reads back
            scene.ed.scene_set(id=box.id, line="rigid", key="mass", values=[2.5])
            self.assertEqual(scene.ed.scene_get(id=box.id, line="rigid", key="mass")["values"], [2.5])
            with self.assertRaisesRegex(ke.OperationError, "no kind 'robot'; the kinds: world physics entity"):
                scene.ed.schema_get(kind="robot")

    def test_the_scene_links_are_one_list_both_ways(self):
        with ke.Scene() as scene:
            low, high = scene.add("box", position=(0, 0.5, 0)), scene.add("box", position=(0, 1.5, 0))
            joint = scene.ed.assembly_joint(a=high.id, b=low.id, type="hinge", anchor=[0, 1, 0], axis=[0, 0, 1])["id"]
            group = scene.group(low, high)
            links = {(r["kind"], r["from"], r["to"]) for r in scene.ed.relation_list()["relations"]}
            self.assertEqual(links, {("object.parent", low.id, group.id), ("object.parent", high.id, group.id),
                                     ("link.a", joint, high.id), ("link.b", joint, low.id)})
            self.assertEqual(scene.ed.relation_list(to=low.id)["relations"], [{"kind": "link.b", "from": joint, "to": low.id}])
            with self.assertRaisesRegex(ke.OperationError, "no relation kind 'parent'.*object.parent"):
                scene.ed.relation_list(kind="parent")

    def test_the_play_range_is_a_word_of_the_world_line(self):
        # scene.world.duration: where a window's play and take end - a new scene's is 10 s; this host has no clock, so it
        # only keeps the number
        with ke.Scene() as scene:
            self.assertEqual(scene.world.duration, 10)
            scene.world.duration = 2.5
            self.assertEqual(scene.world.duration, 2.5)
            self.assertIn(" duration 2.5", scene.ed.world_get()["text"])
            scene.world.duration = 0
            self.assertNotIn("duration", scene.ed.world_get()["text"])

    def test_a_key_takes_its_slope(self):
        # sequence_key_set velocity: the slope a smooth key goes through - its Bezier handles in the window's curves
        with ke.Scene() as scene:
            box = scene.add("box", position=(0, 1, 0))
            scene.ed.sequence_key(ids=[box.id], time=0)
            scene.ed.scene_move(ids=[box.id], by=[0, 1, 0])
            scene.ed.sequence_key(ids=[box.id], time=2)
            scene.ed.sequence_key_set(id=box.id, time=2, velocity=[0, 0.5, 0])
            self.assertIn("key time 2 position 0 2 0 rotation 0 0 0 velocity 0 0.5 0 interp smooth", scene.ed.scene_get()["text"])
            with self.assertRaisesRegex(ke.OperationError, "velocity"):
                scene.ed.sequence_key_set(id=box.id, time=2, velocity=[1, 2])

    def test_an_older_program_is_named_when_an_operation_is_unknown(self):
        # protocol_version: a client built for N works with every program of N and later; an operation the program does
        # not know is a typo when the versions agree, and «the program is older» when it is behind the package
        with ke.Scene() as scene:
            self.assertEqual(scene.ed.ops_list(families=["ops"])["protocol_version"], ke.PROTOCOL_VERSION)
            with self.assertRaises(ke.OperationError) as same:
                scene.ed.scene_ad(shape="box")
            self.assertNotIn("protocol", str(same.exception))
            real = scene._client.call
            scene._client.call = lambda op, py=None, **a: {k: v for k, v in real(op, py, **a).items() if k != "protocol_version"}
            with self.assertRaisesRegex(ke.OperationError, "the program speaks protocol 0, this kinetica package 1: the program is older"):
                scene.ed.scene_ad(shape="box")
            scene._client.call = real

    def test_the_take_starts_before_the_play_range_ends(self):
        # scene.world.record_from: where the window's take starts; never at or after the end, the refusal names both
        with ke.Scene() as scene:
            scene.world.duration = 5
            scene.world.record_from = 2
            self.assertEqual(scene.world.record_from, 2)
            self.assertIn(" record_from 2", scene.ed.world_get()["text"])
            with self.assertRaisesRegex(ke.OperationError, "record_from 6 is not before duration 5"):
                scene.world.record_from = 6
            self.assertEqual(scene.world.record_from, 2)

    def test_a_force_of_its_own_body(self):
        # body=: the force is that body's own - a metre of arrow is 3 m/s of it; a neighbour half a metre away feels nothing
        with ke.Scene() as scene:
            scene.world.gravity = (0, 0, 0)
            box = scene.add("box", position=(0, 2, 0), role="rigid")
            near = scene.add("box", position=(0.5, 2, 0), role="rigid")
            scene.add_force(body=box)
            scene.step(2)
            moving = scene.measure(objects=[box, near])
            self.assertAlmostEqual(moving[f"{box.id}/velocity y"], 3, delta=1e-2)
            self.assertAlmostEqual(moving[f"{near.id}/velocity y"], 0, delta=1e-6)
            with self.assertRaises(OperationError) as caught:
                scene.add_force("radial", "impulse", body=box)
            self.assertIn("directional", str(caught.exception))

    def test_fire_sends_its_id_alone(self):
        # force_fire refuses every key but id, and a window's client adds the console line as one more key
        with ke.Scene() as scene:
            push = scene.add_force()
            sent, real = [], scene._client.call
            scene._client.call = lambda op, py=None, **args: sent.append((op, py, args)) or real(op, py, **args)
            scene.step(1)
            push.fire()
        self.assertIn(("force_fire", None, {"id": push.id}), sent)

    def test_a_fired_force_gives_a_box_its_velocity(self):
        with ke.Scene() as scene:
            box = scene.add("box", position=(0, 3, 0), role="rigid")
            scene.world.gravity = (0, 0, 0)
            push = scene.add_force()
            push.start = 100
            with self.assertRaises(OperationError) as caught:
                push.fire()
            self.assertIn("not running", str(caught.exception))
            scene.step(1)
            self.assertAlmostEqual(scene.measure(objects=[box])[f"{box.id}/velocity y"], 0, delta=1e-4)
            push.fire()
            scene.step(2)
            channels = scene.measure(objects=[box])
            self.assertAlmostEqual(channels[f"{box.id}/velocity y"], 3, delta=1e-3)  # a field push: 3 m/s to every body, whatever it weighs


if __name__ == "__main__":
    unittest.main()


# A post and an arm on it: the bodies the role invariants are tried on.
POST_AND_ARM = [{"as": "post", "op": "scene_add", "args": {"shape": "box", "position": [0, 0.5, 0], "size": [0.1, 1, 0.1], "fixed": True, "role": "rigid"}},
                {"as": "arm", "op": "scene_add", "args": {"shape": "box", "position": [0.2, 1.05, 0], "size": [0.4, 0.04, 0.04], "role": "rigid"}}]


def motion(ed, ids, frames=240):
    """Every number sim_measure gives of the bodies `ids` after `frames` frames: what a sensor or a composition must not change."""
    ed.sim_step(frames=frames, state=False)
    return {c["id"]: c["value"] for c in ed.sim_measure(objects=ids)["channels"] if isinstance(c["value"], (int, float))}


@unittest.skipUnless(built(), "build/kinetica-core is not built; run: cmake --build build --target kinetica-core")
class RoleInvariants(unittest.TestCase):
    def test_a_sensor_does_not_change_the_world(self):
        # Constitution, article 17: a sensor only reads. A DC motor spins the arm, a ball falls on it; every kind of sensor
        # on the arm and on its joint (a current sensor on its motor too), and the bodies move bit for bit as with none.
        def run(sensors):
            with ke.Scene() as scene:
                ed = scene.ed
                r = ed.scene_batch(ops=POST_AND_ARM + [
                    {"as": "joint", "op": "assembly_joint", "args": {"a": "$arm", "b": "$post", "type": "hinge", "anchor": [0, 1.05, 0], "axis": [0, 0, 1]}},
                    {"op": "assembly_drive", "args": {"joint": "$joint", "kind": "dcmotor", "voltage": 6, "resistance": 2, "constant": 0.3}},
                    {"op": "scene_add", "args": {"shape": "sphere", "position": [0.3, 1.6, 0], "size": [0.1, 0.1, 0.1], "role": "rigid"}},
                    {"op": "scene_add", "args": {"shape": "box", "position": [0, -0.05, 0], "size": [4, 0.1, 4], "fixed": True, "role": "collider"}}])
                arm, joint, ball = (r["results"][k]["id"] for k in (1, 2, 4))
                if sensors:
                    faces = {"optical_flow": "-y", "imu": "+y", "barometer": "+y", "gnss": "+y"}
                    for kind in ("imu", "sonar", "touch", "lidar", "optical_flow", "barometer", "gnss", "camera", "stereo"):
                        ed.assembly_sensor(target=arm, kind=kind, face=faces.get(kind, "+x"))
                    for kind in ("wrench", "effort", "current"):
                        ed.assembly_sensor(joint=joint, kind=kind)
                    ed.assembly_encoder(joint=joint)
                    self.assertEqual(len(ed.scene_list(kind="sensor")["objects"]), 13)
                return motion(ed, [arm, ball])
        bare, sensed = run(False), run(True)
        self.assertGreater(len(bare), 10)
        self.assertEqual(sensed, bare)

    def test_a_composition_is_its_parts(self):
        # Constitution, article 19: assembly_actuator (a joint and its servo in one step) is assembly_joint and
        # assembly_drive given one by one - the same joint block but its name, the same motion bit for bit.
        def run(parts):
            with ke.Scene() as scene:
                ed = scene.ed
                post, arm = (x["id"] for x in ed.scene_batch(ops=POST_AND_ARM)["results"])
                if parts:
                    joint = ed.assembly_joint(a=arm, b=post, type="hinge", axis=[0, 0, 1])["id"]
                    ed.assembly_drive(joint=joint, kind="servo")
                else:
                    joint = ed.assembly_actuator(kind="rotary", a=arm, b=post, axis=[0, 0, 1])["id"]
                block = "\n".join(line for line in ed.scene_get(id=joint)["text"].splitlines() if not line.startswith("joint "))
                ed.assembly_drive(joint=joint, target=0.8)
                return block, motion(ed, [arm])
        (whole, moved), (parts, parts_moved) = run(False), run(True)
        self.assertIn("drive rx stiffness", whole)
        self.assertEqual(parts, whole)
        self.assertEqual(parts_moved, moved)
