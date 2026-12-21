"""Graph assembly through the SDK, the agent tool and an optional isolated editor.
Run KE_GRAPH_EDITOR_TEST=1 python3 tools/test_graph_compile.py with a built window.
"""
import copy
import json
import os
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

import ke_editor
import ke_editor_mcp as mcp
import kinetica
from kinetica.node_worker import assembly, signature

SPRINT = Path(ke_editor.EDITOR_DIR) / "examples/scenes/depz/depz_two_wheels_stereo_sprint.kscene"


class RobotGuide(unittest.TestCase):
    """Use only the public recipe and IDs from this run. Check motion, not just the response."""

    def exercise(self, call):
        hints = call("ops_list", names=["assembly_joint", "assembly_drive"], brief=True)["ops"]
        self.assertEqual({op["name"] for op in hints}, {"assembly_joint", "assembly_drive"})
        self.assertTrue(all(set(op) == {"name", "args", "kind"} for op in hints))
        self.assertIn('guide {"topic":"graph"}', mcp.handle({"method": "initialize"})["instructions"])
        topic = mcp.handle({"method": "tools/call", "params": {"name": "guide", "arguments": {"topic": "graph"}}})
        batch, doc = [json.loads(block) for block in re.findall(r"```json(.*?)```", topic["content"][0]["text"], re.S)]
        rows = call("scene_batch", **batch)["results"]
        arm, joint, encoder = [rows[i]["id"] for i in (1, 2, 4)]
        for node in doc["nodes"]:
            if "object" in node:
                node["object"] = {"ENCODER": encoder, "JOINT": joint}[node["object"]]
        self.assertEqual(call("assembly_check")["problems"], [])
        old = call("graph_compile")
        self.assertFalse(old["document"]["nodes"])
        typo = copy.deepcopy(doc)
        typo["wires"][0]["out"] = "angel"
        with self.assertRaisesRegex(ke_editor.EditorError, "#1.*angel.*angle"):
            call("graph_compile", document=typo, revision=old["revision"], apply=True)
        hidden = copy.deepcopy(doc)
        hidden["nodes"][0]["hidden"] = ["out1"]
        with self.assertRaisesRegex(ke_editor.EditorError, "out|port"):
            call("graph_compile", document=hidden, revision=old["revision"], apply=True)
        self.assertEqual(call("graph_compile")["document"], old["document"])
        check = call("graph_compile", document=doc, revision=old["revision"])
        self.assertFalse(check["applied"])
        self.assertEqual(old["revision"], check["revision"])
        self.assertTrue(call("graph_compile", document=doc, revision=old["revision"], apply=True)["applied"])
        self.assertEqual(call("graph_get")["wires"][0]["from_port"], "angle")

        # A rejected edit must identify a real directed cycle, not every blocked card.
        before = call("graph_compile")
        for kind, port in (("meanAngle", "angle"), ("cube", "position")):
            cyclic = {
                "nodes": [dict(id=i, type=kind, name=f"N{i}", x=10*i, y=0) for i in (1, 7, 11, 17)],
                "wires": [{"from": a, "to": b, "out": port, "in": port}
                          for a, b in ((7, 1), (7, 11), (11, 17), (17, 7))],
            }
            with self.assertRaises(ke_editor.EditorError) as error:
                call("graph_compile", document=cyclic, revision=before["revision"], apply=True)
            suffix = r"\.position" if kind == "cube" else ""
            path = [int(i) for i in re.findall(r"#(\d+)" + suffix, str(error.exception))]
            self.assertEqual(len(path), 4, str(error.exception))
            self.assertEqual(path[0], path[-1])
            self.assertEqual(set(zip(path, path[1:])), {(7, 11), (11, 17), (17, 7)})
            self.assertEqual(call("graph_compile"), before)

        def angle():
            rows = call("sim_measure", joints=[joint])["channels"]
            return next(c["value"] for c in rows if c["id"] == f"{joint}/rx coordinate")

        for impulse in (.5, -.5):
            call("sim_step", frames=5, state=False)
            call("sim_impulse", body=arm, impulse=[0, 0, impulse])
            call("sim_step", frames=12, state=False)
            self.assertGreater(abs(angle()), .1)
            nodes = {n["id"]: n for n in call("graph_get")["nodes"]}
            self.assertLess(nodes[1]["values"]["angle"] * nodes[2]["values"]["angularSpeed"], 0)
            call("sim_step", frames=143, state=False)
            self.assertLess(abs(angle()), .02)
            call("sim_stop")

    def exercise_arm(self, call):
        topic = mcp.handle({"method": "tools/call", "params": {"name": "guide", "arguments": {"topic": "arm"}}})
        batch = json.loads(topic["content"][0]["text"].split("```json", 1)[1].split("```", 1)[0])
        arm = call("scene_batch", **batch)["results"][3]["id"]
        self.assertEqual(call("assembly_check")["problems"], [])

        def centre_x():
            rows = call("sim_measure", objects=[arm])["channels"]
            return next(c["value"] for c in rows if c["id"] == f"{arm}/centre x")

        call("sim_step", frames=30, state=False)
        start = centre_x()
        call("controller_input", values={"move": [1, 0]})
        call("sim_step", frames=90, state=False)
        self.assertGreater(centre_x() - start, .1)
        call("sim_stop")

    def test_sdk(self):
        try:
            kinetica.core.find_core()
        except FileNotFoundError as error:
            self.skipTest(str(error))
        with kinetica.Scene() as scene:
            self.exercise(lambda name, **args: getattr(scene.ed, name)(**args))
            scene.ed.scene_new()
            self.exercise_arm(lambda name, **args: getattr(scene.ed, name)(**args))

    @unittest.skipUnless(os.getenv("KE_GRAPH_EDITOR_TEST") == "1", "requires the built editor")
    def test_compact_mcp(self):
        def call(name, **args):
            if name not in offered:
                name, args = "editor_call", {"op": name, "args": args}
            reply = mcp.handle({"method": "tools/call", "params": {"name": name, "arguments": args}})
            if reply["isError"]:
                raise ke_editor.EditorError(reply["content"][0]["text"])
            return json.loads(reply["content"][0]["text"])

        with ke_editor.hidden() as ed, patch.object(mcp, "_editor", ed), patch.object(mcp, "TYPING", False), \
             patch.object(mcp, "FAMILIES", ["compact"]), patch.object(mcp, "_names", None), \
             patch.object(ke_editor, "reachable", return_value=True):
            self.addCleanup(ed.close)
            offered = {t["name"] for t in mcp.handle({"method": "tools/list"})["tools"]}
            self.assertEqual(offered, set(mcp.COMPACT) | {"editor_call", "editor_launch", "guide"})
            ed.scene_new()
            self.exercise(call)
            ed.scene_new()
            self.exercise_arm(call)


class AssemblyTests(unittest.TestCase):
    def test_literal_only(self):
        doc = {"nodes": [{"name": 'Тест "True"', "id": 8, "x": -50, "pinned": True}], "wires": []}
        self.assertEqual(assembly(f"ed.graph_compile(document={doc!r}, apply=True)")["document"], doc)
        for value in ("fn()", "{'x': fn()}", "{'x': [1+2]}", "{'x': 1, 'x': 2}",
                      "{'x': 1e999}", "{**d}", "{'x': (1, 2)}", "{'x': f'{1}'}"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                assembly(f"ed.graph_compile(document={value}, apply=True)")
        for source in ("ed.graph_edit(action='clear')", "ed.graph_compile(document={}, apply=False)",
                       "ed.graph_compile(document={}, apply=True); fn()", "import sys"):
            with self.subTest(source=source), self.assertRaises((ValueError, SyntaxError)):
                assembly(source)

    def test_sdk_and_agent_contract(self):
        class Recorder:
            def call(self, op, py=None, **args):
                return op, args

        editor = kinetica.Scene(client=Recorder()).editor
        self.assertEqual(editor.graph_compile(), ("graph_compile", {"apply": False}))
        self.assertEqual(editor.graph_compile("s", revision="v", apply=True),
                         ("graph_compile", {"source": "s", "revision": "v", "apply": True}))
        self.assertIn("graph_compile", mcp.AGENT)

    def test_roles_are_declared_not_inferred_from_names(self):
        plain = signature("def compute(turn: float) -> float: return turn")
        self.assertNotIn("roles", plain)
        typed = signature('def compute(x: Annotated[float,"drive.turn"]) -> Annotated[float,"drive.turn"]: return x')
        self.assertEqual(typed["roles"], {"in.x": "drive.turn", "out.value": "drive.turn"})
        self.assertEqual(typed["channels"], plain["channels"])
        with self.assertRaises(ValueError):
            signature("def compute(x: Annotated[float, fn()]) -> float: return x")

    @unittest.skipUnless(os.getenv("KE_GRAPH_EDITOR_TEST") == "1", "requires the built editor")
    def test_examples(self):
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {
            "XDG_CONFIG_HOME": root, "XDG_DATA_HOME": root, "KE_JOURNAL": root + "/ops.jsonl"
        }), ke_editor.hidden() as ed:
            self.addCleanup(ed.close)
            cases = sorted(SPRINT.parents[1].rglob("*.kscene.graph.json"))
            self.assertIn(Path(str(SPRINT) + ".graph.json"), cases)
            for path in cases:
                with self.subTest(path=path.name):
                    ed.scene_open(file=str(path).removesuffix(".graph.json"))
                    export = ed.graph_compile()
                    expected = json.loads(path.read_text(encoding="utf8"))
                    self.assertEqual([n["id"] for n in export["document"]["nodes"]],
                                     sorted(n["id"] for n in expected["nodes"]))
                    self.assertEqual(len(export["document"]["wires"]), len(expected["wires"]))
                    preview = ed.graph_compile(source=export["python"])
                    self.assertEqual(preview["document"], export["document"])
                    self.assertEqual(preview["python"], export["python"])

    @unittest.skipUnless(os.getenv("KE_GRAPH_EDITOR_TEST") == "1", "requires the built editor")
    def test_replay_and_remove_observer(self):
        from test_graph_runtime import CORRIDOR, sample
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {
            "XDG_CONFIG_HOME": root, "XDG_DATA_HOME": root, "KE_JOURNAL": root + "/ops.jsonl"
        }), ke_editor.hidden() as ed, kinetica.Scene() as sdk:
            self.addCleanup(ed.close)
            for path, count in ((CORRIDOR, 30), (CORRIDOR.with_name("two_wheels_slalom.kscene"), 150)):
                with self.subTest(path=path.name):
                    ed.scene_open(file=str(path))
                    sdk.open(str(path))
                    sdk.load_graph(path, trust_code=True)
                    for n in ed.graph_compile()["document"]["nodes"]:
                        if n["type"] == "code":
                            ed.graph_edit(action="code_enable", id=n["id"], on=True)
                    for index in range(count):
                        if index == 50:
                            # At 5 s drop the read-only body card in the editor only.
                            ed.graph_edit(action="delete", id=18)
                            self.assertNotIn(18, [n["id"] for n in ed.graph_get()["nodes"]])
                        self.assertEqual(sample(ed), sample(sdk.ed), f"frame {6*(index+1)}")
                    ed.sim_stop()
                    sdk.stop()

    @unittest.skipUnless(os.getenv("KE_GRAPH_EDITOR_TEST") == "1", "requires the built editor")
    def test_sprint_round_trip(self):
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {
            "XDG_CONFIG_HOME": root, "XDG_DATA_HOME": root, "KE_JOURNAL": root + "/ops.jsonl"
        }), ke_editor.hidden() as ed, patch.object(mcp, "_editor", ed):
            self.addCleanup(ed.close)
            ed.scene_open(file=str(SPRINT))
            sdk = kinetica.Scene(client=ed).editor
            old = sdk.graph_compile()
            doc = old["document"]
            self.assertEqual((len(doc["nodes"]), len(doc["wires"])), (12, 16))
            self.assertIn(24, [n["id"] for n in doc["nodes"]])
            self.assertIn("right_speed", old["python"])
            check = sdk.graph_compile(old["python"])
            self.assertEqual(check["document"], doc)
            self.assertEqual(check["python"], old["python"])
            self.assertEqual(check["mechanics"], ed.assembly_check())
            wires = {(w["from"], w["to"]): w for w in ed.graph_get()["wires"]}
            self.assertEqual(wires[4, 6]["from_port"], "right_speed")
            self.assertEqual(wires[4, 6]["to_port"], "angularSpeed")
            self.assertEqual(wires[4, 6]["state"], "disabled")
            self.assertNotIn("value", wires[4, 6])
            self.assertEqual(wires[24, 17]["state"], "sampled")
            self.assertEqual(wires[24, 17]["value"], {"sensor": 24})
            self.assertEqual(wires[17, 4]["role"], "drive.turn")
            annotated = copy.deepcopy(doc)
            pilot = next(n for n in annotated["nodes"] if n["id"] == 17)
            pilot["properties"] = {"purpose": "Вести робота по трассе"}
            preview = ed.graph_compile(document=annotated)
            self.assertEqual(ed.graph_compile(source=preview["python"])["document"], annotated)
            self.assertEqual(ed.graph_compile(), old)
            swapped = copy.deepcopy(doc)
            for wire in swapped["wires"]:
                if wire["from"] == 17 and wire["to"] == 4:
                    wire["in"] = 1 - wire["in"]
            with self.assertRaisesRegex(kinetica.OperationError, "throttle.*turn"):
                ed.graph_compile(document=swapped, apply=True)
            self.assertEqual(ed.graph_compile(), old)
            # A passive scope must not erase the role for the next connection.
            swapped["nodes"].append({"id": 90, "name": "Probe", "type": "scope"})
            first = next(w for w in swapped["wires"] if w["from"] == 17)
            swapped["wires"].insert(0, {"from": 17, "out": first["out"], "to": 90})
            first.update({"from": 90, "out": 0})
            with self.assertRaises(kinetica.OperationError):
                ed.graph_compile(document=swapped)
            self.assertEqual(ed.graph_compile(), old)
            self.assertFalse(check["applied"])
            self.assertFalse(ed.graph_compile(document=doc, apply=True)["applied"])
            for change in (
                lambda d: d["nodes"].append(d["nodes"][0]),
                lambda d: d["nodes"][0].update(object=999999),
                lambda d: d["nodes"][0].update(unknown=True),
                lambda d: d["nodes"][3].update(file="missing_assembly_node.py"),
                lambda d: d["nodes"][3].update(returns=["value", "value"]),
                lambda d: d["wires"].append(d["wires"][0]),
                lambda d: d["wires"][-1].update(out="unknown"),
                lambda d: d["wires"].append({"from": 1, "out": 0, "to": 5, "in": 0}),
            ):
                bad = copy.deepcopy(doc)
                change(bad)
                with self.assertRaises(kinetica.OperationError):
                    ed.graph_compile(document=bad, apply=True)
                self.assertEqual(ed.graph_compile(), old)
            ed.graph_edit(action="clear")
            with self.assertRaises(kinetica.OperationError):
                sdk.graph_compile(old["python"], apply=True, revision=old["revision"])
            empty = ed.graph_compile()
            self.assertEqual(empty["document"], {"nodes": [], "wires": []})
            answer = mcp.handle({"method": "tools/call", "params": {"name": "graph_compile",
                                 "arguments": {"source": old["python"], "apply": True, "revision": empty["revision"]}}})
            self.assertFalse(answer["isError"], answer)
            built = json.loads(answer["content"][0]["text"])
            self.assertTrue(built["applied"])
            self.assertEqual(ed.graph_compile(), old)
            ed.graph_edit(action="undo")
            self.assertEqual(ed.graph_compile(), empty)
            ed.graph_edit(action="redo")
            self.assertEqual(ed.graph_compile(), old)
            self.assertFalse(any(n["enabled"] for n in ed.graph_get()["nodes"] if n["type"] == "code"))
            ed.sim_play()
            try:
                with self.assertRaises(kinetica.OperationError):
                    ed.graph_compile(document=empty["document"], apply=True)
                self.assertEqual(ed.graph_compile(), old)
            finally:
                ed.sim_stop()


if __name__ == "__main__":
    unittest.main()
