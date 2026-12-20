"""The Python side of plugins (clients/python/kinetica/plugin.py), without an editor: a command's fields become the schema the
editor's form and MCP read (type, default, unit, range, choices, the label's words, in the function's order); a plain
default is a field too; an error points at the author's file and line, not at the SDK's; the hooks of a run answer on
their own wire (editor/RunHooks.h) - who the plugin is first, then play, every tick and stop in order, a tick's commands
merged, the bodies' truth only to a hook of the physics, a hook's mistake with its line; a chart of the panel is data, and
what a hook shows on the panel goes with its frame's answer; a process pool of a plugin ends with the plugin; a plugin
told to end runs its @on_quit first; a component with start / tick / stop runs on each object that has it - it finds its
sensor through the tree, reads the frame's readings with no call, and one of the physics sees its own body."""
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "clients", "python"))
from kinetica import plugin  # noqa: E402
from kinetica.plugin import command, component, field, on_play, on_stop, on_tick, show, ui  # noqa: E402
from kinetica.scene import Scene  # noqa: E402

ran = []  # the run's hooks, as they were called


@on_play
def started(scene):
    ran.append("play")


@on_tick
def control(scene, dt, sensors):
    ran.append("tick")
    return {7: {"target": sensors[5]["reading"] * 2}}  # no sensor 5: the author's mistake, this line


@on_tick(world=True)
def wind(scene, dt, bodies):
    show(pushed=bodies[3]["mass"])
    goal = plugin.path_setpoint(11)
    if goal is not None:
        show(target_x=goal["position"][0])
    return {3: {"force": [bodies[3]["mass"], 0, 0]}}


ui.panel("Ветер", ui.chart("Сила", {"pushed": "по x"}, unit="Н"), place="bottom")


@on_stop
def stopped(scene):
    ran.append("stop")


@command(label="Ряд", key="Ctrl+Shift+R")
def row(scene, count: int = field(5, range=(1, 30), label="Сколько"), gap: float = field(0.1, unit="м"),
        solid: bool = True, colour: str = field("red", choices=("red", "blue"))):
    """A row."""
    return {"made": count}


def beat(path):
    """A worker's job for ever: a dot a twentieth of a second, while it lives."""
    while True:
        with open(path, "ab") as f:
            f.write(b".")
        time.sleep(0.05)


class PluginSdk(unittest.TestCase):
    def test_subframe_contacts_and_local_queries(self):
        from unittest.mock import Mock, patch
        from kinetica import Scene

        scene = Scene(client=Mock())
        seen = []

        def record(scene, hit):
            pair = (hit["b"], hit["a"])
            seen.append((hit["phase"], scene.is_touching(*pair)))
            return {9: {"duty": 0.0}}

        hits = [{"a": 1, "b": 5, "time": t, "phase": phase}
                for t, phase in enumerate(("begin", "stay", "end"), 1)]
        with patch.dict(plugin._contact_hooks, {phase: [record] for phase in plugin._contact_hooks}), \
                patch.dict(plugin._hooks, {"tick": []}):
            commands = plugin._run_hooks(scene, "tick", {"contact_events": hits})
        self.assertEqual(seen, [("begin", True), ("stay", True), ("end", False)])
        self.assertEqual(commands, {"9": {"duty": 0.0}})
        scene._client.call.assert_not_called()
        scene._client.call.return_value = {"contacts": [{"a": 0, "b": 12}]}
        self.assertTrue(scene.is_touching(12, 0))
        self.assertFalse(scene.is_touching(12, 12))

    def test_a_pool_ends_with_its_plugin(self):
        """process_pool: its worker beats while the plugin lives; the plugin's process killed (as the editor ends it),
        the worker ends too - its beats stop."""
        with tempfile.TemporaryDirectory() as folder:
            beats = os.path.join(folder, "beats")
            here = os.path.dirname(os.path.abspath(__file__))
            code = (f"import sys, time; sys.path[:0] = [{here!r}]; import test_plugin_sdk as t; "
                    f"pool = t.plugin.process_pool(1); pool.submit(t.beat, {beats!r}); time.sleep(60)")
            parent = subprocess.Popen([sys.executable, "-c", code])
            try:
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline and (not os.path.exists(beats) or os.path.getsize(beats) < 3):
                    time.sleep(0.1)
                self.assertGreaterEqual(os.path.getsize(beats) if os.path.exists(beats) else 0, 3, "the worker never beat")
            finally:
                parent.kill()
                parent.wait()
            time.sleep(1.0)  # the worker's guard ends it at once; a beat in flight lands
            size = os.path.getsize(beats)
            time.sleep(0.6)
            self.assertEqual(os.path.getsize(beats), size, "the worker beats on after its plugin was killed")

    @unittest.skipIf(os.name == "nt", "the editor ends a plugin with SIGTERM on Linux and macOS; on Windows it is killed")
    def test_a_plugin_told_to_end_runs_its_quit(self):
        """@on_quit: the plugin's process ended as the editor ends it (SIGTERM) runs it first - a device's stream stopped,
        its port closed - and each function once though another fails."""
        with tempfile.TemporaryDirectory() as folder:
            mark = os.path.join(folder, "mark")
            here = os.path.dirname(os.path.abspath(__file__))
            code = (f"import sys, time; sys.path[:0] = [{here!r}]; import test_plugin_sdk as t; "
                    f"t.plugin.on_quit(lambda scene: 1 / 0); t.plugin.on_quit(lambda scene: open({mark!r}, 'w').write('bye')); "
                    f"t.plugin._ending(None); open({mark!r} + '.ready', 'w').close(); time.sleep(60)")
            child = subprocess.Popen([sys.executable, "-c", code], stderr=subprocess.DEVNULL)
            try:
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline and not os.path.exists(mark + ".ready"):
                    time.sleep(0.05)
                child.terminate()
                self.assertEqual(child.wait(timeout=10), 0)
            finally:
                if child.poll() is None:
                    child.kill()
            with open(mark) as left:
                self.assertEqual(left.read(), "bye")

    def test_start_runs_each_once_whatever_the_others_do(self):
        """@on_start: before any ▶ or command, each function once, in order, though another fails."""
        ran = []
        plugin.on_start(lambda scene: 1 / 0)
        plugin.on_start(lambda scene: ran.append(scene))
        plugin._start("the scene")
        plugin._start("again")
        self.assertEqual(ran, ["the scene"])

    def test_every_plugin_has_a_passport(self):
        # docs/contracts/editor-plugin.md, «Паспорт»: the editor's and the examples' plugins each say what they are
        root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
        found = 0
        for folder in ("plugins", os.path.join("examples", "plugins")):
            for name in sorted(os.listdir(os.path.join(root, folder))):
                d = os.path.join(root, folder, name)
                if not (os.path.isfile(os.path.join(d, "plugin.py")) or os.path.isfile(os.path.join(d, "Cargo.toml"))):
                    continue
                found += 1
                with self.subTest(plugin=name), open(os.path.join(d, "README.md"), encoding="utf-8") as f:
                    first = f.readline()
                    self.assertTrue(first.startswith("# ") and f"`{name}`" in first, first)
                if folder != "plugins":  # an example's words are a person's: English beside them (its catalog)
                    with self.subTest(plugin=name, catalog=True), open(os.path.join(d, "i18n", "en.json"), encoding="utf-8") as f:
                        self.assertIsInstance(json.load(f), dict)
        self.assertGreaterEqual(found, 7)

    def test_nothing_but_titles_over_the_scene(self):
        # docs/constitution.md, article 15: the scene is for the world - a net, a chart, a brain's state go to a panel
        # (ui.panel, ui.svg) or «Графики»; a drawing in the frame (space "screen") is only a film's title or a replay's
        root = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
        titles = {"narration/plugin.py", "formula/plugin.py", "arena/show.py"}  # a film's card, a formula's, a replay's
        # the editor's own folders always; kinetica-plugins when it is checked out beside (on a developer's machine, not in CI)
        folders = [os.path.join(root, "plugins"), os.path.join(root, "examples", "plugins"), os.path.join(root, "..", "kinetica-plugins")]
        seen = 0
        for top in folders:
            for base, dirs, files in os.walk(top):
                dirs[:] = [d for d in dirs if d not in ("agents", "journal", "__pycache__", ".git")]
                for name in files:
                    if not name.endswith(".py") or name.startswith("test_"):
                        continue
                    path = os.path.join(base, name)
                    rel = os.path.relpath(path, top).replace(os.sep, "/")
                    seen += top != folders[2]
                    with open(path, encoding="utf-8") as f:
                        text = f.read()
                    if rel not in titles:
                        with self.subTest(file=rel):
                            self.assertNotRegex(text, r"""space\s*[=:]\s*["']screen["']""",
                                                f"{rel} draws over the scene: a panel is the place (constitution, article 15)")
        self.assertGreater(seen, 10)

    def test_command_registered(self):
        self.assertIn("row", plugin._commands)
        self.assertEqual(plugin._commands["row"]["label"], "Ряд")
        self.assertEqual(plugin._commands["row"]["key"], "Ctrl+Shift+R")

    def test_obsolete_name_is_no_format(self):
        @plugin.command(obsolete="new_load", opens=".x")
        def old_load(scene, path: str):
            return scene.ed.new_load(path=path)
        try:
            c = plugin._commands["old_load"]
            self.assertEqual((c["obsolete"], c["opens"]), ("new_load", []))  # an operation that answers, no format, no button
        finally:
            plugin._commands.pop("old_load", None)

    def test_fields_become_schema(self):
        args = plugin._args(row)
        self.assertEqual(list(args), ["count", "gap", "solid", "colour"])
        self.assertEqual(args["count"], {"type": "integer", "default": 5, "label": "Сколько", "minimum": 1, "maximum": 30})
        self.assertEqual(args["gap"]["unit"], "м")
        self.assertEqual(args["gap"]["type"], "number")
        self.assertEqual(args["solid"], {"type": "boolean", "default": True, "label": "solid"})
        self.assertEqual(args["colour"]["enum"], ["red", "blue"])

    def test_field_of_a_scene_object(self):
        said = field(ref="joint", label="Сустав", help="what to turn").schema("joint")
        self.assertEqual(said, {"type": "integer", "ref": "joint", "label": "Сустав", "help": "what to turn"})  # no default: it must be said
        self.assertEqual(field(7, ref="encoder").schema("encoder")["default"], 7)

    def test_gizmo_fields_and_drawings(self):
        self.assertEqual(field(30.0, unit="°", range=(0, 360), handle="dial").schema("angle")["handle"], "dial")
        self.assertEqual(field((0.4, 0.2, 0.6), handle="box").schema("size"), {"type": "vector", "default": [0.4, 0.2, 0.6], "label": "size", "handle": "box"})
        drawn = []  # a ring and a box are the editor's to work out (view_draw): the SDK only passes the words on
        send, plugin._Draw._send = plugin._Draw._send, lambda self, key, colour=None, **what: drawn.append(what)
        try:
            plugin.draw.circle("ring", (0, 1, 0), 2)
            plugin.draw.circle("tilted", center=(0, 0, 0), radius=1.0, axis=(1, 1, 0))
            plugin.draw.box("edges", centre=(0, 0.5, 0), size=(1, 1, 2))  # centre: the first name, taken as center
        finally:
            plugin._Draw._send = send
        self.assertEqual(drawn, [{"circle": {"center": [0.0, 1.0, 0.0], "radius": 2.0, "axis": [0.0, 1.0, 0.0]}},
                                 {"circle": {"center": [0.0, 0.0, 0.0], "radius": 1.0, "axis": [1.0, 1.0, 0.0]}},
                                 {"box": {"center": [0.0, 0.5, 0.0], "size": [1.0, 1.0, 2.0]}}])
        coloured = []  # color, the word of every 3D standard, and colour, the first name, are one
        send, plugin._Draw._send = plugin._Draw._send, lambda self, key, colour=None, **what: coloured.append(colour)
        try:
            plugin.draw.line("a", [(0, 0, 0), (1, 0, 0)], color=(1, 0, 0))
            plugin.draw.line("b", [(0, 0, 0), (1, 0, 0)], colour=(0, 1, 0))
        finally:
            plugin._Draw._send = send
        self.assertEqual(coloured, [(1, 0, 0), (0, 1, 0)])

    def test_a_filled_picture_and_the_change_hook(self):
        drawn = []  # the outlines, the space and the object are the editor's to draw (view_draw): the SDK passes the words on
        send, plugin._Draw._send = plugin._Draw._send, lambda self, key, colour=None, **what: drawn.append((key, colour, what))
        try:
            plugin.draw.fill("sign", ["M 0 0 L 1 0 L 0 1 Z"], object=7, at=(0, 0.4, 0), space="label", scale=0.05, colour="#ffcc00")
            plugin.draw.fill("board", ["M 0 0 L 1 0 L 0 1 Z"], turn=(0, 90, 0))
            plugin.draw.fill("title", ["M 0 0 L 1 0 L 0 1 Z"], space="screen", place=(0.5, 0.1), scale=0.06, stroke="#000000", stroke_width=0.08)
        finally:
            plugin._Draw._send = send
        row = ["M 0 0 L 1 0 L 0 1 Z"]
        self.assertEqual(drawn, [("sign", "#ffcc00", {"fill": row, "at": [0.0, 0.4, 0.0], "space": "label", "scale": 0.05, "object": 7}),
                                 ("board", None, {"fill": row, "at": [0.0, 0.0, 0.0], "space": "world", "scale": 1.0, "turn": [0.0, 90.0, 0.0]}),
                                 ("title", None, {"fill": row, "at": [0.0, 0.0, 0.0], "space": "screen", "scale": 0.06, "place": [0.5, 0.1],
                                                  "stroke": [0.0, 0.0, 0.0], "stroke_width": 0.08})])
        before = list(plugin._changes)
        try:
            hook = plugin.on_change(lambda scene: None)
            self.assertIs(plugin._changes[-1], hook)  # told when the plugin's components change, and once at its start
        finally:
            plugin._changes[:] = before

    def test_svg_is_data(self):
        self.assertEqual(ui.network(), {"kind": "network"})
        self.assertEqual(ui.svg("net", height=260), {"kind": "svg", "name": "net", "height": 260})
        self.assertEqual(ui.svg("net"), {"kind": "svg", "name": "net"})

    def test_chart_is_data(self):
        self.assertEqual(plugin._panel["children"], [{"kind": "chart", "title": "Сила", "lines": [{"name": "pushed", "label": "по x"}], "unit": "Н"}])
        self.assertEqual(ui.chart("Углы", ["a", "b"])["lines"], [{"name": "a", "label": "a"}, {"name": "b", "label": "b"}])
        steps = ui.chart("Обучение", {"best": "лучший", "mean": "средний"}, unit="м", x="generation")  # a step, not the run's time
        self.assertEqual((steps["x"], steps["x_label"], steps["unit"]), ("generation", "generation", "м"))
        words = ui.chart("Обучение", ["best"], x={"generation": "поколение"})
        self.assertEqual((words["x"], words["x_label"], words["lines"]), ("generation", "поколение", [{"name": "best", "label": "best"}]))
        self.assertNotIn("x", ui.chart("Время", ["a"]))  # without x everything stays as it was
        show(pushed=1.0)  # no editor and no hook running: nowhere to say it, and no mistake

    def test_error_points_at_author(self):
        try:
            row(None, count="x") + 1  # a dict plus an int: the author's own line
        except TypeError as error:
            where = plugin._where(error)
        self.assertTrue(where.startswith("test_plugin_sdk.py:"), where)
        self.assertIn("TypeError", where)

    def test_a_component_runs_on_its_objects(self):
        log, calls = [], []

        class Editor:  # what the editor answers: a frame (2) with a shaft (9) and an IMU under it (5)
            rows = [{"id": 2, "kind": "entity", "name": "Рама"}, {"id": 9, "kind": "joint", "name": "Вал"},
                    {"id": 5, "kind": "sensor", "name": "IMU 1", "parent": 2}]

            def call(self, op, py=None, **args):
                calls.append(op)
                if op == "component_list":
                    return {"components": [{"id": 2, "values": {"motor": 9}}] if args["type"].endswith("hold") else [{"id": 2, "values": {}}]}
                if op == "scene_list":
                    return {"objects": [r for r in self.rows if "parent" not in args or r.get("parent") == args["parent"]]}
                if op == "scene_get":
                    return {"lines": [["imu", "noise", 1]], "name": next(r["name"] for r in self.rows if r["id"] == args["id"])}
                raise AssertionError(f"no {op} in a frame")

        @component(label="Держит")
        class Hold:
            gain = field(2.0)
            motor = field(ref="joint")

            def start(self):
                self.imu = self.object.find("IMU 1")
                log.append(("start", self.object.id, self.motor.id, self.imu.id))

            def tick(self, dt):
                return {self.motor: {"velocity": self.gain * self.imu.gyro[2]}}

            def stop(self):
                log.append("stop")

        @component(label="Воздух", physics=True)
        class Air:
            def tick(self, dt):
                return {self.object: {"force": [0, self.body["mass"] * 9.81, 0]}}

        try:
            scene = Scene(Editor())
            plugin._run_components(scene, "play", {})
            calls.clear()
            commands = plugin._run_components(scene, "tick", {"dt": 0.01, "sensors": [{"id": 5, "kind": "imu", "gyro": [0, 0, 0.5]}],
                                                              "bodies": {"2": {"mass": 0.4}}})
            plugin._run_components(scene, "stop", {})
            self.assertEqual(log, [("start", 2, 9, 5), "stop"])
            self.assertEqual(commands, {"9": {"velocity": 1.0}, "2": {"force": [0, 0.4 * 9.81, 0]}})
            self.assertEqual(calls, [], "a tick reads its frame: no call")
            self.assertEqual(plugin._ticking, [], "Стоп: they are gone")
        finally:
            plugin._components.pop("hold"), plugin._components.pop("air")

    def test_run_hooks_on_their_wire(self):
        editor = socket.socket()
        editor.bind(("127.0.0.1", 0))
        editor.listen(1)
        editor.settimeout(10)
        taken = []  # the plugin's side waits for {"ok": true}: the editor's side answers from a thread

        def take():
            wire, _ = editor.accept()
            wire.settimeout(10)
            lines = wire.makefile("rb")
            taken.extend([wire, lines, json.loads(lines.readline())])
            wire.sendall(b'{"ok": true}\n')

        import threading
        accepting = threading.Thread(target=take)
        accepting.start()
        thread = plugin._run_wire(None, editor.getsockname()[1], "ticker", "secret")
        accepting.join(10)
        wire, lines, hello = taken
        self.assertEqual(hello, {"name": "ticker", "token": "secret", "hooks": ["play", "tick", "stop", "tick:world"]})

        def event(call, name, **args):
            wire.sendall((json.dumps({"call": call, "event": name, "args": args}) + "\n").encode())
            return json.loads(lines.readline())

        self.assertEqual(event(1, "play"), {"call": 1, "commands": {}, "draw": []})
        answer = event(2, "tick", dt=0.016, sensors=[{"id": 5, "kind": "encoder", "reading": 0.25}],
                       bodies={"3": {"mass": 2.0}}, goals={"11": {"position": [1, 2, 3], "rotation": [0, 90, 0]}})
        self.assertEqual(answer, {"call": 2, "commands": {"7": {"target": 0.5}, "3": {"force": [2.0, 0, 0]}}, "draw": [],
                                  "show": {"pushed": 2.0, "target_x": 1}})  # what the hook showed on the panel: with the frame's answer
        wrong = event(3, "tick", dt=0.016, sensors=[], bodies={"3": {"mass": 2.0}})
        self.assertEqual(wrong["call"], 3)
        self.assertRegex(wrong["error"], r"^test_plugin_sdk\.py:\d+: KeyError: 5$")
        self.assertEqual(event(4, "stop"), {"call": 4, "commands": {}, "draw": []})
        self.assertEqual(ran, ["play", "tick", "tick", "stop"])
        lines.close()
        wire.close()
        editor.close()
        thread.join(10)
        self.assertFalse(thread.is_alive(), "the wire closed: its thread ends")


if __name__ == "__main__":
    unittest.main()
