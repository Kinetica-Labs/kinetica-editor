"""Windowless execution, explicit Code permission and repeatability across scene hosts."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import copy
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
from kinetica import OperationError, Scene  # noqa: E402
from kinetica.core import find_core  # noqa: E402

SCENES = ROOT / "examples/scenes"
CORRIDOR = SCENES / "two_wheels_corridor.kscene"
STEREO = SCENES / "depz/depz_two_wheels_stereo_sprint.kscene"
LIBRARY = ROOT / "build" / ("kinetica_c.dll" if os.name == "nt" else
                           "libkinetica_c.dylib" if sys.platform == "darwin" else "libkinetica_c.so")


def native():
    return Scene.native(LIBRARY, ROOT / "data")


def sample(ed):
    ed.sim_step(frames=6, state=False)
    nodes = ed.graph_get()["nodes"]
    pose = ed.sim_state(ids=[2])["shapes"][0]
    return (pose["position"], {n["id"]: n.get("values", {}) for n in nodes if n["id"] in (1, 4, 7, 8, 17, 22)})


class GraphRuntime(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            find_core()
        except FileNotFoundError as exc:
            raise unittest.SkipTest(str(exc)) from exc

    def test_shipped_documents(self):
        files = sorted(SCENES.rglob("*.kscene.graph.json"))
        self.assertIn(Path(str(CORRIDOR) + ".graph.json"), files)
        with Scene() as scene:
            for path in files:
                with self.subTest(path=path.name):
                    scene.open(str(path).removesuffix(".graph.json"))
                    document = json.loads(path.read_text(encoding="utf8"))
                    result = scene.editor.graph_compile(document=document, apply=True)
                    self.assertEqual(scene.editor.graph_compile(result["python"])["document"], document)
                    state = scene.ed.graph_get()
                    self.assertEqual(len(state["nodes"]), len(document["nodes"]))
                    self.assertEqual(len(state["wires"]), len(document["wires"]))
                    self.assertFalse(any(n.get("enabled") for n in state["nodes"] if n["type"] == "code"))

    def test_validation_is_atomic(self):
        with Scene() as scene:
            scene.open(str(CORRIDOR))
            scene.load_graph(CORRIDOR)
            old = scene.editor.graph_compile()
            with self.assertRaisesRegex(OperationError, "disabled"):
                scene.step()
            with self.assertRaises(TypeError):
                scene.load_graph(CORRIDOR, trust_code="false")
            with self.assertRaisesRegex(OperationError, "revision"):
                scene.editor.graph_compile(old["python"], apply=True, revision="outdated")
            for change in (
                lambda d: d["nodes"].append(d["nodes"][0]),
                lambda d: d["nodes"][0].update(type="unknown"),
                lambda d: next(n for n in d["nodes"] if n["type"] == "joint").update(inputs=["value"]),
                lambda d: d["wires"].append(d["wires"][0]),
                lambda d: d["wires"][0].update(out="no_such_output"),
                lambda d: d["wires"][0].update(to=99999),
            ):
                bad = copy.deepcopy(old["document"])
                change(bad)
                with self.assertRaises(OperationError):
                    scene.editor.graph_compile(document=bad, apply=True)
                self.assertEqual(scene.editor.graph_compile(), old)
            scope = {"id": 1, "type": "scope", "inputs": ["Signal"], "outputs": ["signal"]}
            with self.assertRaisesRegex(OperationError, "cycle"):
                scene.editor.graph_compile(document={"nodes": [scope], "wires": [
                    {"from": 1, "out": "signal", "to": 1, "in": "Signal"}]}, apply=True)

    def test_error_never_reuses_a_command(self):
        with tempfile.TemporaryDirectory() as tmp, Scene() as scene:
            file = Path(tmp) / "robot.kscene"
            folder = Path(str(file) + ".graph")
            folder.mkdir()
            (folder / "action.py").write_text("def compute() -> float: return 1 / 0", encoding="utf8")
            doc = {"nodes": [{"type": "code", "id": 1, "inputs": [], "channels": [],
                              "outputs": ["value"], "file": "action.py"}], "wires": []}
            Path(str(file) + ".graph.json").write_text(json.dumps(doc), encoding="utf8")
            scene.load_graph(file, trust_code=True)
            with self.assertRaisesRegex(OperationError, "ZeroDivisionError"):
                scene.step()
            node = scene.ed.graph_get()["nodes"][0]
            self.assertIn("ZeroDivisionError", node["error"])
            self.assertEqual(node["values"], {})

    @unittest.skipUnless(LIBRARY.is_file(), "build kinetica_c")
    def test_control_replay(self):
        reference = None
        for create in (Scene, native):
            with create() as scene:
                scene.open(str(CORRIDOR))
                scene.load_graph(CORRIDOR, trust_code=True)
                for _ in range(2):
                    run = [sample(scene.ed) for i in range(30)]
                    self.assertNotEqual(run[0][0], run[-1][0])
                    self.assertIn("left_speed", run[-1][1][4])
                    self.assertIn("turn", run[-1][1][17])
                    if reference is None:
                        reference = run
                    self.assertEqual(reference, run)
                    scene.stop()
                scene.load_graph(CORRIDOR)
                with self.assertRaisesRegex(OperationError, "disabled"):
                    scene.step()

    @unittest.skipUnless(LIBRARY.is_file(), "build kinetica_c")
    def test_parallel_robots(self):
        def drive(scene):
            scene.open(str(CORRIDOR))
            scene.load_graph(CORRIDOR, trust_code=True)
            return [sample(scene.ed) for _ in range(10)]

        with native() as single:
            expected = drive(single)
        with ExitStack() as stack, ThreadPoolExecutor(max_workers=4) as pool:
            scenes = [stack.enter_context(native()) for _ in range(8)]
            for run in pool.map(drive, scenes):
                self.assertEqual(run, expected)

    @unittest.skipUnless(LIBRARY.is_file(), "build kinetica_c")
    def test_independent_worlds(self):
        def run(scene):
            scene.ed.sim_step(frames=20, state=False)
            state = scene.ed.sim_state()
            state.pop("step_ms", None)
            return state

        def make(stack, index):
            scene = stack.enter_context(native())
            scene.add("box", role="rigid", name=f"test{index}", position=[0, 1 + index * .1, 0])
            return scene

        for count in (1, 8, 32):
            with ExitStack() as stack, ThreadPoolExecutor(max_workers=6) as pool:
                worlds = [make(stack, i) for i in range(count)]
                parallel = list(pool.map(run, worlds))
                for index, state in enumerate(parallel):
                    with ExitStack() as single:
                        self.assertEqual(state, run(make(single, index)))

    @unittest.skipUnless(importlib.util.find_spec("cv2") and importlib.util.find_spec("numpy"), "OpenCV and NumPy")
    def test_stereo_needs_an_observation(self):
        import numpy as np
        calls = []

        def observe(sensor, ns):
            calls.append((sensor, ns))
            return np.full((256, 512), 160, dtype=np.int16), 300., .08

        with Scene() as scene:
            scene.open(str(STEREO))
            with self.assertRaisesRegex(ValueError, "stereo"):
                scene.load_graph(STEREO, trust_code=True)
            scene.load_graph(STEREO, trust_code=True, stereo=observe)
            _, values = sample(scene.ed)
            self.assertEqual(len(calls), 6)
            self.assertEqual({k for k, _ in calls}, {24})
            self.assertGreater(calls[-1][1], calls[0][1])
            self.assertIn("throttle", values[17])


if __name__ == "__main__":
    unittest.main()
