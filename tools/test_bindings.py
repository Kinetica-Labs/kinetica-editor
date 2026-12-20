"""The bindings' contract (docs/contracts/bindings.md): every language's first rung gives the C one's answer byte for byte -
a box falls 60 frames and sim_measure answers, sent by the operations' own classes (level 2) - every binding has exactly
the contract's level-1 names, and the level-2 classes are what tools/gen_bindings.py writes from the core's ops_list now. Python
compares decoded replies through both the child process and the C library. A missing build or toolchain skips with the reason.

    python3 tools/test_bindings.py        (after cmake --build build: kinetica_c, ke-hello-c, kinetica-core, kinetica_jni)
"""
import json
import os
import re
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, "build")
sys.path.insert(0, os.path.join(ROOT, "clients", "python"))
from kinetica.core import Core, find_core  # noqa: E402
from kinetica import OperationError, Scene  # noqa: E402

LIB = Path(BUILD) / ("kinetica_c.dll" if os.name == "nt" else
                     "libkinetica_c.dylib" if sys.platform == "darwin" else "libkinetica_c.so")
DATA = Path(ROOT) / "data"


def run(cmd, **env):
    done = subprocess.run(cmd, cwd=ROOT, capture_output=True, env={**os.environ, "DOTNET_NOLOGO": "1", "DOTNET_CLI_TELEMETRY_OPTOUT": "1", **env},
                          timeout=900)
    return done.returncode, done.stdout, done.stderr.decode(errors="replace")[-600:]


# Each language: the tool it needs, how its first rung runs, and its level-1 names as its source spells them.
LANGUAGES = {
    "rust": ("cargo", ["cargo", "run", "-q", "--manifest-path", "clients/rust/Cargo.toml", "--example", "hello"], {},
             "clients/rust/src/lib.rs", [r"pub fn open\(data_dir: &str\) -> Result<Scene, String>", r"pub fn call\(&mut self, op: &str, args_json: &str\) -> String",
                                         r"impl Drop for Scene"]),
    "csharp": ("dotnet", ["dotnet", "run", "-v", "q", "--project", "examples/csharp"], {"LD_LIBRARY_PATH": BUILD, "DYLD_LIBRARY_PATH": BUILD},
               "clients/csharp/Kinetica.cs", [r"public Scene\(string dataDir\)", r"public string Call\(string op, string argsJson = \"\"\)", r"public void Dispose\(\)"]),
    "java": ("java", ["java", "-Djava.library.path=" + BUILD, "-cp", os.path.join(BUILD, "java"), "examples/java/Hello.java"], {},
             "clients/java/kinetica/Scene.java", [r"public Scene\(String dataDir\)", r"public String call\(String op, String argsJson\)", r"public void close\(\)"]),
}


class Bindings(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        hello = os.path.join(BUILD, "ke-hello-c")
        if not os.path.isfile(hello):
            raise unittest.SkipTest("the C rung is not built: cmake --build build --target ke-hello-c")
        code, cls.answer, err = run([hello])
        assert code == 0, err

    def test_every_language_answers_as_c(self):
        for name, (tool, cmd, env, _, _) in LANGUAGES.items():
            with self.subTest(language=name):
                if not shutil.which(tool):
                    self.skipTest(f"{name}: no {tool} on this machine")
                if name == "java" and not os.path.isdir(os.path.join(BUILD, "java", "kinetica")):
                    self.skipTest("java: kinetica_jni is not built (CMake found no JDK)")
                code, out, err = run(cmd, **env)
                self.assertEqual(code, 0, f"{name}: {err}")
                self.assertEqual(out, self.answer, f"{name} answers otherwise than C")

    def test_python_over_the_wire_answers_as_c(self):
        try:
            find_core()
        except FileNotFoundError:
            self.skipTest("kinetica-core is not built")
        core = Core()
        try:
            box = core.call("scene_add", shape="box", role="rigid", position=[0, 1, 0])["id"]
            core.call("sim_step", frames=60, state=False)
            self.assertEqual(core.call("sim_measure", objects=[box]), json.loads(self.answer))
        finally:
            core.close()

    def test_python_in_process_answers_as_c(self):
        with Scene.native(LIB, DATA) as scene:
            box = scene.add("box", role="rigid", position=[0, 1, 0])
            scene.ed.sim_step(frames=60, state=False)
            self.assertEqual(scene.ed.sim_measure(objects=[box.id]), json.loads(self.answer))

    def test_native_errors_and_ownership(self):
        with self.assertRaisesRegex(RuntimeError, "sensors"):
            Scene.native(LIB, DATA / "no-such-folder")
        with Scene.native(LIB, DATA) as scene:
            robot = scene.add(name="Робот α")
            with Scene.native(LIB, DATA) as second:
                self.assertNotIn("Робот α", [obj.name for obj in second.objects])
                second.add(name="Робот β")
                self.assertNotIn("Робот β", [obj.name for obj in scene.objects])
            with self.assertRaises(OperationError):
                scene.ed.scene_list(bogus=True)
            self.assertEqual(scene.objects[robot.id].name, "Робот α")
        scene.close()
        with self.assertRaises(ConnectionError):
            scene.ed.scene_list()
        with Scene.native(LIB, DATA) as another:
            self.assertNotIn("Робот α", [obj.name for obj in another.objects])

    def test_native_and_process_physics(self):
        # No window, Python nodes or pilot. Compare every body, joint, sensor and contact at the same ticks.
        try:
            find_core()
        except FileNotFoundError:
            self.skipTest("kinetica-core is not built")
        folder = Path(ROOT) / "examples/scenes"
        scenes = [folder / "ur5e.kscene"]
        scenes.extend(p.with_suffix("").with_suffix("") for p in sorted(folder.rglob("*.kscene.graph.json")))
        for path in scenes:
            with self.subTest(scene=path.name):
                self.compare_physics(path)

    def compare_physics(self, path):
        with Scene.native(LIB, DATA) as native, Scene() as process:
            self.assertEqual(native.ed.ops_list(), process.ed.ops_list())
            for scene in (native, process):
                scene.open(str(path))
            self.assertEqual(native.ed.assembly_check(), process.ed.assembly_check())
            for frames in (1, 9, 50):
                states = []
                for scene in (native, process):
                    result = scene.ed.sim_step(frames=frames, state=False)
                    self.assertEqual(result["completed_frames"], frames)
                    state = scene.ed.sim_state()
                    state.pop("step_ms", None)  # Wall-clock duration, not simulated time.
                    states.append(state)
                self.assertEqual(*states)

    def test_the_operations_classes_are_current(self):
        # Level 2 is written by tools/gen_bindings.py from the core's ops_list: an operation changed, the files follow.
        try:
            find_core()
        except FileNotFoundError:
            self.skipTest("kinetica-core is not built")
        code, out, err = run([sys.executable, os.path.join(ROOT, "tools", "gen_bindings.py"), "--check"])
        self.assertEqual(code, 0, (out.decode() + err).strip() + " - run python3 tools/gen_bindings.py")

    def test_every_binding_has_the_level_one_names(self):
        for name, (_, _, _, source, names) in LANGUAGES.items():
            with self.subTest(language=name):
                with open(os.path.join(ROOT, source), encoding="utf-8") as f:
                    text = f.read()
                missing = [n for n in names if not re.search(n, text)]
                self.assertEqual(missing, [], f"{source}: the contract's names (docs/contracts/bindings.md, level 1)")


if __name__ == "__main__":
    unittest.main(verbosity=2)
