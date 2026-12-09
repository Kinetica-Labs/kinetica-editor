"""The names' contract (docs/contracts/names.md) held against the operations the editor has: tests/data/ops-list.json,
the answer of ops_list recorded from the window by tools/record_window_transcript.py, and the answers that recording
holds (tests/data/window-transcript.jsonl) - its --check keeps both current.

The registry only grows: every operation the editor has is in it, every name in it (but reserved) is still there,
names follow the grammar, every argument word is a row of the dictionary in its type, every answer key a row of its
own, every word the scene file's reader knows (read off its code) a row of the scene's words, and every public name
of the Python package and its keyword words rows of the package's. A new operation or a new
word fails here until its row is written - the name is decided once, on purpose, and never changed after.

    cd tools && python3 -m unittest test_names
"""
import ast
import json
import os
import re
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOC = os.path.join(ROOT, "docs", "contracts", "names.md")
OPS = os.path.join(ROOT, "tests", "data", "ops-list.json")
TRANSCRIPT = os.path.join(ROOT, "tests", "data", "window-transcript.jsonl")
READER = os.path.join(ROOT, "src", "scene", "SceneGraph.cpp")
CONTROLS = os.path.join(ROOT, "src", "scene", "SceneOpsControllers.cpp")
PACKAGE = ("scene", "objects", "plugin", "client", "core")  # the modules of clients/python/kinetica whose names are its API
NAME = re.compile(r"[a-z][a-z0-9_]*\Z")
TIERS = ("stable", "testing", "obsolete", "reserved")


def section(text, number):
    """The text of «## <number>. ...» up to the next «## »."""
    found = re.search(r"^## " + re.escape(number) + r"\. .*?$(.*?)(?=^## |\Z)", text, re.M | re.S)
    if not found:
        raise AssertionError(f"{DOC} has no section «## {number}.»")
    return found.group(1)


def rows(text):
    """The cells of a table's rows that start with a word in backticks."""
    return [[cell.strip() for cell in line.strip().strip("|").split("|")] for line in text.splitlines() if line.startswith("| `")]


def kind(schema):
    """An argument's type as the dictionary writes it, from its JSON Schema."""
    simple = {"integer": "int", "number": "number", "boolean": "bool", "string": "str", "object": "{}"}
    t = schema.get("type")
    if t in simple:
        return simple[t]
    if t != "array":
        return "any"
    items, size = schema.get("items", {}), schema.get("minItems")
    if items.get("type") == "number" and size and size == schema.get("maxItems"):
        return f"[{size}]"
    return {"integer": "[int]", "string": "[str]", "array": "[[]]"}.get(items.get("type"), "[]")


class Names(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(DOC, encoding="utf-8") as f:
            text = cls.text = f.read()
        cls.areas = {r[0].strip("`") for r in rows(section(text, "4"))}
        cls.verbs = set(re.findall(r"`([a-z]+)`", [p for p in section(text, "5").split("\n\n") if p.strip()][-1]))  # its last paragraph
        cls.words = {}
        for r in rows(section(text, "6")):
            cls.words.setdefault((r[0].strip("`"), r[1].strip("`")), []).append(r)
        cls.registry = {}
        for tier, names in re.findall(r"^### (\w+)\n(.*?)(?=^### |\Z)", section(text, "7"), re.M | re.S):
            for name in re.findall(r"`([a-z0-9_]+)`", names):
                cls.registry.setdefault(name, []).append(tier)
        with open(OPS, encoding="utf-8") as f:
            cls.ops = {o["name"]: o for o in json.load(f)["ops"]}

    def test_every_operation_is_in_the_registry(self):
        missing = sorted(set(self.ops) - {n for n, t in self.registry.items() if "reserved" not in t})
        self.assertEqual(missing, [], f"operations not in {DOC} section 7: add each under «### testing»")

    def test_every_operation_a_help_names_is_there(self):
        # What a help names is what the editor has: assembly_sensor's once sent the agent to sensor_capture, never made.
        known = set(self.ops) | set(self.registry)
        named = re.compile(r"\b((?:%s)_[a-z][a-z0-9_]*[a-z0-9])\b" % "|".join(sorted(self.areas)))
        stray = sorted({(name, word) for name, o in self.ops.items() for word in named.findall(o.get("help", "")) if word not in known})
        self.assertEqual(stray, [], "a help names an operation the editor has not got: name the one it has")

    def test_no_registered_operation_is_gone(self):
        gone = sorted(n for n, t in self.registry.items() if "reserved" not in t and n not in self.ops)
        self.assertEqual(gone, [], "registered operations the editor no longer has: a name is never removed or renamed - "
                                   "an unreleased one moves to «### reserved»")
        back = sorted(n for n, t in self.registry.items() if "reserved" in t and n in self.ops)
        self.assertEqual(back, [], "reserved names are never taken again")

    def test_each_name_is_registered_once_in_a_known_tier(self):
        for name, tiers in self.registry.items():
            self.assertEqual(len(tiers), 1, f"{name} is in more than one tier: {tiers}")
            self.assertIn(tiers[0], TIERS, f"{name}: no tier «{tiers[0]}»")

    def test_names_follow_the_grammar(self):
        for name in self.ops:
            self.assertRegex(name, NAME)
            area = name.split("_")[0]
            self.assertIn(area, self.areas, f"{name}: area «{area}» is not in section 4")
            if self.registry.get(name) == ["testing"]:  # the grammar binds new names; released ones stay as they were
                verb = name.split("_")[1] if "_" in name else ""
                self.assertIn(verb, self.verbs, f"{name}: a new operation is <area>_<verb>[_<what>], «{verb}» is not in section 5")

    def test_every_argument_is_a_word_of_the_dictionary(self):
        unknown = sorted({f"{w} ({kind(s)}) in {n}" for n, o in self.ops.items() for w, s in o["schema"].get("properties", {}).items()
                          if (w, kind(s)) not in self.words})
        self.assertEqual(unknown, [], f"argument words not in {DOC} section 6: write the row - its meaning, unit, tier - first")

    def test_every_answer_key_is_a_word_of_the_registry(self):
        keys = {r[0].strip("`"): r for r in rows(section(self.text, "8"))}
        found = {}

        def walk(value, op):
            if isinstance(value, dict):
                for key, inner in value.items():
                    if key.isdigit():  # an id as a key: {"7": {...}}
                        walk(inner, op)
                        continue
                    found.setdefault(key, set()).add(op)
                    if key not in ("schema", "values"):  # JSON Schema's words; a plugin's fields
                        walk(inner, op)
            elif isinstance(value, list):
                for inner in value:
                    walk(inner, op)

        with open(TRANSCRIPT, encoding="utf-8") as f:
            for line in list(f)[1:]:
                row = json.loads(line)
                if "request" in row and "answer" in row:
                    walk(row["answer"], row["request"]["op"])
        unknown = sorted(f"{k} (in {', '.join(sorted(ops))})" for k, ops in found.items() if k not in keys)
        self.assertEqual(unknown, [], f"answer keys not in {DOC} section 8: write the row - its meaning, unit, tier - first")
        for key, row in keys.items():
            self.assertRegex(key, NAME)
            self.assertEqual(len(row), 4, f"answer key «{key}»: a row is key | meaning | tier | instead")
            self.assertIn(row[2], TIERS, f"answer key «{key}»: no tier «{row[2]}»")
            if row[2] == "obsolete":
                self.assertIn(row[3].strip("`"), keys, f"answer key «{key}» is obsolete: its «instead» is a key of section 8")

    def test_every_word_the_scene_reader_knows_is_in_the_registry(self):
        words = {r[0].strip("`"): r for r in rows(section(self.text, "9"))}
        with open(READER, encoding="utf-8") as f:
            code = re.sub(r"//[^\n]*", "", f.read())
        code = re.sub(r'\{"([a-z][a-z0-9_]*)", "[^"]*", "[^"]*",', r'{"\1",', code)  # a key's row: its word, not its form and unit
        known = set(re.findall(r'"([a-z][a-z0-9_]*)"', code))  # what it compares and the tables it reads and writes by
        for literal in re.findall(r'<< "((?:[^"\\]|\\.)*)"', code):  # what it writes: "  collider kind "
            known |= {w for w in literal.replace("\\n", " ").split() if NAME.match(w)}
        with open(CONTROLS, encoding="utf-8") as f:  # the words of a controller's bindings: bind("gamepad", {"left_stick"})
            for device, inputs in re.findall(r'bind\("([a-z0-9_]+)", \{([^}]*)\}', f.read()):
                known |= {device} | {w for w in re.findall(r'"([a-z][a-z0-9_]*)"', inputs)}
        unknown = sorted(known - set(words))
        self.assertEqual(unknown, [], f"words of the scene file not in {DOC} section 9: write the row - where, meaning, tier - first")
        for word, row in words.items():
            self.assertRegex(word, NAME)
            self.assertEqual(len(row), 5, f"scene word «{word}»: a row is word | where | meaning | tier | instead")
            self.assertIn(row[3], TIERS, f"scene word «{word}»: no tier «{row[3]}»")
            if row[3] == "obsolete":
                self.assertIn(row[4].strip("`"), words, f"scene word «{word}» is obsolete: its «instead» is a word of section 9")

    def test_every_public_python_name_and_its_words_are_in_the_registry(self):
        names_text, _, words_text = section(self.text, "10").partition("### Слова аргументов Python")
        names = {r[0].strip("`"): r for r in rows(names_text)}
        own = {r[0].strip("`"): r for r in rows(words_text)}
        public, keywords = set(), {}
        with open(os.path.join(ROOT, "clients", "python", "kinetica", "__init__.py"), encoding="utf-8") as f:
            exported = next(ast.literal_eval(n.value) for n in ast.parse(f.read()).body
                            if isinstance(n, ast.Assign) and any(getattr(t, "id", "") == "__all__" for t in n.targets))
        for module in PACKAGE:
            with open(os.path.join(ROOT, "clients", "python", "kinetica", module + ".py"), encoding="utf-8") as f:
                tree = ast.parse(f.read())
            for node in tree.body:
                if isinstance(node, ast.Assign):  # a constant the package gives out (__all__): a name of it, as a function is
                    public.update(t.id for t in node.targets if isinstance(t, ast.Name) and t.id.isupper() and t.id in exported)
                    continue
                if not isinstance(node, (ast.FunctionDef, ast.ClassDef)) or (node.name.startswith("_") and node.name != "_Draw"):
                    continue
                owner = "draw" if node.name == "_Draw" else node.name  # draw = _Draw(): its methods are draw.<name>
                if node.name != "_Draw":
                    public.add(node.name)
                functions = [(node.name, node)] if isinstance(node, ast.FunctionDef) else \
                    [(f"{owner}.{f.name}", f) for f in node.body if isinstance(f, ast.FunctionDef) and not f.name.startswith("_")]
                for name, function in functions:
                    public.add(name)
                    for arg in function.args.args + function.args.kwonlyargs:
                        if arg.arg not in ("self", "cls"):
                            keywords.setdefault(arg.arg, set()).add(name)
        self.assertEqual(sorted(public - set(names)), [], f"public names of the package not in {DOC} section 10: write the row first")
        gone = sorted(set(names) - public)
        self.assertEqual(gone, [], "registered names the package no longer has: a public name is never removed or renamed")
        words = {w for w, _ in self.words} | set(own)
        unknown = sorted(f"{w} (in {', '.join(sorted(where))})" for w, where in keywords.items() if w not in words)
        self.assertEqual(unknown, [], "keyword words neither in section 6 nor in section 10's own list: write the row first")
        for word, row in own.items():
            self.assertRegex(word, NAME)
            self.assertIn(row[2], TIERS, f"Python word «{word}»: no tier «{row[2]}»")
            if row[2] == "obsolete":
                self.assertIn(row[3].strip("`"), words, f"Python word «{word}» is obsolete: its «instead» is a word of section 6 or 10")

    def test_dictionary_rows_are_well_formed(self):
        words = {w for w, _ in self.words}
        for (word, typ), found in self.words.items():
            self.assertEqual(len(found), 1, f"«{word}» ({typ}) has {len(found)} rows: one meaning a type")
            row = found[0]
            self.assertRegex(word, NAME)
            self.assertEqual(len(row), 5, f"«{word}»: a row is word | type | meaning | tier | instead")
            self.assertIn(row[3], TIERS, f"«{word}» ({typ}): no tier «{row[3]}»")
            instead = row[4].strip("`")
            if row[3] == "obsolete":
                self.assertTrue(instead, f"«{word}» ({typ}) is obsolete: say what instead")
            if instead:
                self.assertIn(instead, words, f"«{word}»: «{instead}» instead - a word of the dictionary")


if __name__ == "__main__":
    unittest.main()
