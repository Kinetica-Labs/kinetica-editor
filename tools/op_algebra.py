#!/usr/bin/env python3
"""The algebra of the editor's operations: every edit and every ordered pair of edits, run on a scene of every kind of
object in kinetica-core (ke.Scene(), about 3 ms a call - no window, no agent), held to laws that need no expected answer.

The operations are the basis; an edit maps a scene to a scene. The laws:
- inverse: an edit and its undo are the identity - the scene's text bit for bit as before (the history makes every edit
  invertible: what it erased is kept to be given back), for one edit and for a pair, (AB)⁻¹ = B⁻¹A⁻¹;
- iso: a scene saved and opened is the same scene;
- words: every answer is a success or a refusal in words - never an internal error, never a dropped connection.
Measured, not a law: the commutator [A, B] - whether AB and BA leave the same scene (ids of what they made aside, blocks
in any order). Arguments come from each operation's schema and the scene's objects (a joint's field gets a joint, a list of
ids an entity); RECIPES gives the few a schema cannot (which line of the scene file to set). Only the standard library::

    python3 tools/op_algebra.py            # singles and every pair: about two minutes; the exit code is the laws broken
    python3 tools/op_algebra.py --sample 300 --json out.json
    python3 tools/op_algebra.py --walk 3 --json walk.json   # the automaton: 3 covers of walks, about a minute
    python3 tools/op_algebra.py --reach    # every scene of the repository built again by operations alone, 2 s
    python3 tools/op_algebra.py --axes     # every product of each edit's properties; every pair of variants: couplings
    python3 tools/op_algebra.py --poison   # every number field of every operation given infinity and NaN: refused in words
    python3 tools/op_algebra.py --poison huge   # numbers held but no world means (1e20 m, 1e-30 m): left out or refused, never a crash

The automaton: a scene's state is infinite, its class finite (the world's mode, the kinds of object held); walks are a
sequence covering array - every ordered triple of the 53 actions in that order in one of them - and each is undone
whole after (unless it undid the scene's own building steps: then the scene is built again). Its curve - classes and
transitions met against steps - flattening is the asymptote.
"""
import argparse
import json
import os
import random
import re
import shutil
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "clients", "python"))
import kinetica as ke  # noqa: E402

LEFT_OUT = {"edit_undo", "edit_redo",            # the inverse itself
            "scene_new", "scene_open",           # a whole new scene: a single only
            "scene_batch"}                       # a composition of the others
# What a schema cannot say: which line of the scene file a set means, a block to put, a type of component, a point list.
E = lambda p, k=0: p["entity"][k]  # noqa: E731 - a body of the fixture
RECIPES = {
    "scene_set": lambda p: {"id": E(p), "line": "shape", "key": "color", "values": [0.9, 0.2, 0.2]},
    "world_set": lambda p: {"line": "world", "key": "gravity", "values": [0, -5, 0]},
    "scene_put": lambda p: {"block": 'entity "Вставка"\n  object id 0\n  shape box size 0.1 0.1 0.1 position 0 2 0 rotation 0 0 0 color 0.5 0.5 0.5\nend\n'},
    "scene_import": lambda p: {"file": os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "examples", "models", "house.obj")},
    "scene_set_parent": lambda p: {"ids": [E(p)], "parent": E(p, 1)},
    "component_set": lambda p: {"id": E(p, 1), "type": "probe.mark", "values": {}},
    "component_remove": lambda p: {"id": E(p), "type": "probe.mark"},
    "assembly_add": lambda p: {"name": "Рука UR5e", "position": [-2, 0, 0]},
    "assembly_camera": lambda p: {"target": E(p), "face": "+x"},
    "assembly_preset": lambda p: {"target": E(p), "preset": "hinge", "face": "+y"},
    "assembly_sensor": lambda p: {"target": E(p), "kind": "imu"},
    "assembly_path": lambda p: {"goal": p["goal"][0], "points": [[2.2, 0.6, 0.2], [2.1, 0.7, 0.1]]},
    "assembly_goal": lambda p: {"effector": p["link"][-1]},
    "assembly_reach": lambda p: {"effector": p["effector"][0], "position": [2.2, 0.6, 0.2]},
    "assembly_drive": lambda p: {"joint": p["hinge"][0], "target": 0.2},
    "assembly_joint": lambda p: {"a": E(p, 1), "b": E(p)},  # two shapes: a joint of one with itself is refused
    "assembly_connect": lambda p: {"ids": [E(p), E(p, 1)], "pattern": "chain"},  # the free shapes stand apart: touching finds none
    "scene_turn": lambda p: {"ids": [E(p)], "axis": "y", "degrees": 30},
    "scene_ungroup": lambda p: {"ids": [p["group"][0]]},
    "assembly_power": lambda p: {"joint": p["motor"][0]},
    "controller_add": lambda p: {"goal": p["goal"][0]},
    "sensor_spec": lambda p: {"sensor": p["sensor"][0], "spec": {}},
    "sequence_key": lambda p: {"ids": [E(p, 1)], "time": 1},
    "sequence_delete_key": lambda p: {"id": E(p), "time": 0},
    "sequence_key_set": lambda p: {"id": E(p), "time": 0, "position": [0, 1, 0]},
}
# A field's name -> the kind of object (scene_list kind) whose id it takes; an id-like field is given even when optional.
POOLS = {"joint": "joint", "joints": "joint", "goal": "goal", "camera": "camera", "sequence": "sequence", "battery": "battery",
         "controller": "controller", "sensor": "sensor", "force": "force", "light": "light"}
ID_FIELDS = {"id", "ids", "target", "body", "camera"}
INTERNAL = re.compile(r"внутренняя ошибка|internal error|terminate|exception", re.I)


SHAPES = ("box", "sphere", "cylinder", "cone", "plane")
FIRST = "box"  # the free shape every probe acts on (--axes runs once with each of SHAPES first)


def fixture(ed):
    """A scene of every kind: the sports car, the UR5e arm, a free shape of each kind (FIRST first), a light, a camera, a
    force, a sequence with a key, a component, and a motor on one of the arm's joints that no driver feeds yet."""
    ed.assembly_add(name="Спорткар", position=[0, 0, 0])
    arm = ed.assembly_add(name="Рука UR5e", position=[2, 0, 0])
    made = [ed.scene_add(shape=shape, position=[x, 0.5, 1], size=[0.2, 0.2, 0.2], role="rigid")["id"]
            for shape, x in zip(sorted(SHAPES, key=lambda k: k != FIRST), (-1, -1.5, -2, -2.5, -3))]
    ed.scene_add_light(kind="point", at=[0, 2, 0])
    ed.scene_add_camera(eye=[3, 2, 3], target=[0, 0, 0])
    ed.scene_add_force(shape="directional", mode="constant", at=[0, 1, 2])
    ed.sequence_add()
    ed.sequence_key(ids=[made[0]], time=0)
    ed.component_set(id=made[0], type="probe.mark", values={})
    hinges = re.findall(r'joint "[^"]*"\n  object id (\d+)\n(?:  [^\n]*\n)*?  free rx\n', ed.scene_get()["text"])
    joint = int(hinges[-1])  # the arm's last hinge: the arm went in after the car
    ed.assembly_drive(joint=joint, kind="dcmotor", voltage=12, resistance=1, constant=0.1)
    return {"motor": [joint], "made": made, "arm": arm["id"]}


def pools(ed, extra):
    """{kind: [ids]} of the scene; "entity": the fixture's free bodies first, then every body; "goal", "effector", "link"
    (a body a joint moves) read from the scene's text."""
    out = dict(extra)
    for o in ed.scene_list()["objects"]:
        out.setdefault(o["kind"], []).append(o["id"])
    text = ed.scene_get()["text"]
    blocks = {int(m.group(1)): m.group(0) for m in re.finditer(r"object id (\d+)[^\n]*\n(?:  [^\n]*\n)*", text)}
    out["goal"] = [i for i, b in blocks.items() if "\n  goal " in b]
    out["effector"] = [int(x) for x in re.findall(r"goal effector (\d+)", text)]
    hinges = {int(i): b for i, b in blocks.items() if "\n  free rx\n" in b and "\n  link a " in b}
    out["hinge"] = list(hinges)
    out["link"] = [int(re.search(r"link a (\d+)", b).group(1)) for b in hinges.values()]
    out["link"] = [i for i in out["link"] if i not in out["effector"]]
    out["entity"] = extra["made"] + [i for i, b in blocks.items() if "\n  rigid " in b and i not in extra["made"] and i not in out["goal"]]
    return out


def value(name, schema, p):
    """An argument from its schema and the scene."""
    if "enum" in schema:
        return schema["enum"][0]
    kind = POOLS.get(name)
    t = schema.get("type")
    if t == "array" and schema.get("minItems") == 3:
        return [0.1, 0.2, 0.3]
    if t == "array":
        return [p.get(kind or "entity", [0])[0]]
    if t == "integer":
        return p.get(kind or "entity", [1])[0]
    if t == "number":
        return 0.1
    if t == "boolean":
        return True
    if t == "string":
        return "Проба"
    if t == "object":
        return {}
    return [p["entity"][0]] if name == "ids" else p["entity"][0]  # an id given as any type


def args_for(op, p):
    if op["name"] in RECIPES:
        return RECIPES[op["name"]](p)
    s = op["schema"]
    given = set(s.get("required", [])) | (ID_FIELDS & set(s["properties"]))
    if {"id", "ids"} <= given:  # one of the two
        given.discard("id")
    return {k: value(k, s["properties"][k], p) for k in given}


class Bench:
    """One kinetica-core with the fixture, put back after every probe by undo - checked, not trusted."""

    def __init__(self):
        self.scene = ke.Scene()
        self.ed = self.scene.ed
        self.extra = fixture(self.ed)
        # a folder of its own, as a scene opened from a file has: scene_pack copies the models from outside it into it
        self.folder = tempfile.mkdtemp(prefix="ke-bench-")
        self.ed.scene_save(file=os.path.join(self.folder, "bench.kscene"))
        self.ed.scene_open(file=os.path.join(self.folder, "bench.kscene"))
        self.pools = pools(self.ed, self.extra)
        self.pools["words"] = {"preset": [x["word"] for x in self.ed.assembly_presets()["presets"]]}
        self.base, self.depth = self.text(), self.steps()
        self.ops = [o for o in self.ed.ops_list()["ops"] if o.get("kind") == "edit" and o["name"] not in LEFT_OUT]

    def close(self):
        """The core stopped and its folder taken away: a night of runs once left 84 folders, 4 GB, in /tmp."""
        self.scene.close()
        shutil.rmtree(self.folder, ignore_errors=True)

    def text(self):
        return self.ed.scene_get()["text"]

    def steps(self):
        return self.ed.edit_redo()["undo_steps"]

    def call(self, op, args):
        """(ok, error), the answer kept in `last` - an exception of the transport is an answer too: the connection dropped."""
        self.last = {}
        try:
            self.last = getattr(self.ed, op)(**args) or {}
            return True, ""
        except ke.client.OperationError as e:
            return False, str(e)
        except Exception as e:  # noqa: BLE001 - the core died or the wire broke: the worst answer
            return False, f"TRANSPORT {type(e).__name__}: {e}"

    def back(self):
        """Undo to the fixture's depth - each undo says how deep the history still is, and nothing redoes on the way -;
        the text must be the fixture's again."""
        self.call("sim_stop", {})
        if self.text() == self.base:
            return True
        for _ in range(10000):
            a = self.ed.edit_undo()
            if not a.get("undone") or a.get("undo_steps", 0) <= self.depth:
                break
        return self.text() == self.base


def canonical(text, made):
    """A scene's text with the ids of what a probe made masked and its blocks sorted: the commutator compares these."""
    blocks = re.split(r"(?<=\nend\n)", text)
    word = re.compile(r"\b(%s)\b" % "|".join(map(str, sorted(made, reverse=True)))) if made else None
    return sorted(word.sub("#", b) if word else b for b in blocks)


def run(sample=None, seed=1):
    bench = Bench()
    ops, p = bench.ops, bench.pools
    laws, singles = [], {}

    def law(kind, what, detail):
        laws.append({"law": kind, "ops": what, "detail": detail[:300]})

    # ---- singles: words, inverse, iso (saved in the scene's own folder: a path relative to it stays the same words)
    for op in ops:
        args = args_for(op, p)
        ok, err = bench.call(op["name"], args)
        singles[op["name"]] = {"ok": ok, "error": err, "args": args}
        if INTERNAL.search(err) or err.startswith("TRANSPORT"):
            law("words", [op["name"]], err)
        if ok:
            text, file = bench.text(), os.path.join(bench.folder, op["name"] + ".kscene")
            if bench.call("scene_save", {"file": file})[0] and bench.call("scene_open", {"file": file})[0] and bench.text() != text:
                law("iso", [op["name"]], "the scene saved and opened differs")
        if not bench.back():
            law("inverse", [op["name"]], "undo did not give the scene back")
            bench.close()
            bench = Bench()
            p = bench.pools
    usable = [o for o in ops if singles[o["name"]]["ok"]]

    # ---- pairs: inverse of the pair, words, the commutator
    pairs = [(a, b) for a in usable for b in usable]
    if sample:
        random.Random(seed).shuffle(pairs)
        pairs = pairs[:sample]
    commute = {}
    for a, b in pairs:
        if a is b:
            continue
        seen = []
        for first, second in ((a, b), (b, a)):
            made = set()
            for op in (first, second):
                ok, err = bench.call(op["name"], args_for(op, p))
                if INTERNAL.search(err) or err.startswith("TRANSPORT"):
                    law("words", [first["name"], second["name"]], err)
            seen.append(bench.text())
            if not bench.back():
                law("inverse", [first["name"], second["name"]], "undo of the pair did not give the scene back")
                bench.close()
                bench = Bench()
                p = bench.pools
        made = {int(i) for i in re.findall(r"object id (\d+)", seen[0] + seen[1])} - {int(i) for i in re.findall(r"object id (\d+)", bench.base)}
        commute[a["name"] + " " + b["name"]] = canonical(seen[0], made) == canonical(seen[1], made)
    bench.close()
    return {"ops": [o["name"] for o in ops], "singles": singles, "pairs": len(commute), "commute": commute, "laws": laws}


# ---- poison: the border of every operation holds a number that is no number -----------------------------------------
# A NaN once crossed four borders unasked - an empty mesh's centre, the view's camera, a click's ray, Box3D's body - and
# Box3D aborted the whole window. Each number field of each operation (and each first coordinate of a number list) is
# given 1e39 and -1e39 - the core's float makes them infinities - and NaN (JSON's NaN token). The laws: the core lives
# (the wire stays), the answer is a success or a refusal in words, no nan or inf is written into the scene, and the world
# then steps five frames alive.
POISON = (1e39, -1e39, float("nan"))
# Numbers the core holds but no world means - a size of 1e20 m, a stiffness at float's edge, a wheel of 1e-30 m - once
# aborted Box3D inside its step: the world keeps WorldLimits (scene/PhysicsSettings.h), what is beyond is left out with a
# note or refused in words. The same laws (--poison huge); what is accepted here is a number, held.
HUGE = (3e38, 1e20, 1e9, 1e5, 1e-30)
NOT_POISONED = LEFT_OUT | {"scene_save", "scene_open", "scene_new", "script_run"}
NON_FINITE = re.compile(r"(?<![\w.])-?(nan|inf)(?![\w])", re.I)


def numeric(v):
    return (isinstance(v, (int, float)) and not isinstance(v, bool)) or (
        isinstance(v, list) and bool(v) and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v))


def poisoned(op, p, values=POISON):
    """(field, bad value, arguments) for each number field of the operation: its own arguments with that one field bad."""
    base = args_for(op, p)
    props = op["schema"].get("properties", {})
    fields = {k for k, v in base.items() if numeric(v)} | {
        k for k, sc in props.items() if sc.get("type") in ("number", "integer") or sc.get("minItems") == 3
        or (sc.get("type") == "array" and sc.get("items", {}).get("type") in ("number", "integer"))}
    for k in sorted(fields):
        v = base.get(k, value(k, props.get(k, {}), p))
        for bad in values:
            yield k, bad, dict(base, **{k: [bad] + list(v[1:]) if isinstance(v, list) and v else bad})


def poison(values=POISON):
    bench = Bench()
    ops = [o for o in bench.ed.ops_list()["ops"] if o["name"] not in NOT_POISONED]
    laws, calls, accepted = [], 0, 0

    def law(kind, op, field, bad, detail):
        laws.append({"law": kind, "ops": [op], "field": field, "value": repr(bad), "detail": detail[:300]})

    for op in ops:
        for field, bad, args in poisoned(op, bench.pools, values):
            calls += 1
            ok, err = bench.call(op["name"], args)
            accepted += ok
            died = err.startswith("TRANSPORT")
            if died or INTERNAL.search(err):
                law("alive" if died else "words", op["name"], field, bad, err)
            if not died:
                m = NON_FINITE.search(bench.text())
                if m:
                    law("finite", op["name"], field, bad, "the scene holds «" + bench.text()[max(0, m.start() - 80):m.end() + 20] + "»")
                stepped, why = bench.call("sim_step", {"frames": 5})
                if why.startswith("TRANSPORT"):
                    died = True
                    law("alive", op["name"], field, bad, "the world died stepping after it: " + why)
            if died or not bench.back():
                bench.close()
                bench = Bench()
    bench.close()
    return {"ops": len(ops), "calls": calls, "accepted": accepted, "laws": laws}


# ---- the automaton: states as classes, walks as a sequence covering array ---------------------------------------------
# A scene's state is infinite (every coordinate a float, any number of objects); its class is finite: the mode of the
# world and which kinds of objects the scene holds. The walks: permutations of all the actions such that every ordered
# triple of actions appears in that order in one of them (a sequence covering array - Kuhn et al., NIST: their number
# grows as the logarithm of the actions, not as their cube). Each walk starts from the fixture and is undone whole after.
KINDS = ("entity", "joint", "sensor", "battery", "driver", "controller", "sequence", "light", "camera", "force", "group", "wheel")
ACTIONS = {"edit_undo": {}, "edit_redo": {}, "scene_new": {}, "sim_step": {"frames": 2}, "sim_stop": {}}


def state(ed):
    """The class of the scene: its world's mode and the kinds of object it holds (more than the floor for entities)."""
    kinds = {}
    for o in ed.scene_list()["objects"]:
        kinds[o["kind"]] = kinds.get(o["kind"], 0) + 1
    held = "".join(k[0] if kinds.get(k, 0) > (1 if k == "entity" else 0) else "·" for k in KINDS)
    return ed.sim_state()["mode"] + " " + held


def sequence_cover(n, seed=1, candidates=30):
    """Permutations of range(n) in which every ordered triple of distinct items appears in that order in some one -
    greedily, each the best of `candidates` random ones."""
    rng, left, out = random.Random(seed), n * (n - 1) * (n - 2), []
    covered = set()
    while len(covered) < left:
        best, gain = None, -1
        for _ in range(candidates):
            perm = list(range(n))
            rng.shuffle(perm)
            new = sum((a, b, c) not in covered for i, a in enumerate(perm) for j, b in enumerate(perm[i + 1:], i + 1) for c in perm[j + 1:])
            if new > gain:
                best, gain = perm, new
        out.append(best)
        covered |= {(a, b, c) for i, a in enumerate(best) for j, b in enumerate(best[i + 1:], i + 1) for c in best[j + 1:]}
    return out


def basis(edges):
    """The fewest actions whose transitions reach every class the walks met, greedily (set cover): what each adds."""
    reach = {}
    for frm, name, ok, to in edges:
        if ok and frm != to:
            reach.setdefault(name, set()).add((frm, to))
    classes = {to for frm, name, ok, to in edges} - {edges[0][0]} if edges else set()
    left, out = set(classes), []
    while left:
        name = max(reach, key=lambda n: len({to for _, to in reach[n]} & left))
        gain = {to for _, to in reach[name]} & left
        if not gain:
            break
        out.append([name, len(gain)])
        left -= gain
    return out


def walk(rounds=1, limit=None):
    """Every walk of the cover run from the fixture: the classes and transitions met, step by step (the coverage curve),
    and the laws - words at every step, the whole walk undone gives the fixture back, the scene at its end saved and
    opened is the same."""
    bench = Bench()
    ops = {o["name"]: o for o in bench.ops}
    names = sorted(ops) + sorted(ACTIONS)
    walks = [perm for seed in range(1, rounds + 1) for perm in sequence_cover(len(names), seed)][:limit]  # each round a cover
    laws, states, transitions, curve, skipped, below = [], set(), set(), [], 0, 0
    for w, perm in enumerate(walks):
        now, deepest = state(bench.ed), bench.depth
        states.add(now)
        for k in perm:
            name = names[k]
            try:
                args = ACTIONS[name] if name in ACTIONS else args_for(ops[name], pools(bench.ed, bench.extra))
            except (IndexError, KeyError):  # nothing of the kind it needs is in the scene now: not applicable here
                skipped += 1
                continue
            ok, err = bench.call(name, args)
            if INTERNAL.search(err) or err.startswith("TRANSPORT"):
                laws.append({"law": "words", "ops": [name], "detail": f"walk {w}: {err}"[:300]})
            if name == "edit_undo" and bench.last.get("undone"):  # how deep the history still is, as the undo says
                deepest = min(deepest, bench.last.get("undo_steps", deepest))
            after = state(bench.ed)
            transitions.add((now, name, ok, after))
            states.add(after)
            now = after
            curve.append([len(curve) + 1, len(states), len(transitions)])
        text, file = bench.text(), os.path.join(bench.folder, f"walk-{w}.kscene")  # its own folder: relative paths stay the same words
        if bench.call("scene_save", {"file": file})[0] and bench.call("scene_open", {"file": file})[0] and bench.text() != text:
            laws.append({"law": "iso", "ops": [f"walk {w}"], "detail": "the scene at the walk's end saved and opened differs"})
        if deepest < bench.depth:  # it undid steps of the fixture's own: what an edit after them dropped no undo gives back
            below += 1
            bench.close()
            bench = Bench()
        elif not bench.back():
            laws.append({"law": "inverse", "ops": [f"walk {w}"], "detail": "the whole walk undone did not give the fixture back"})
            bench.close()
            bench = Bench()
    bench.close()
    return {"actions": names, "rounds": rounds, "walks": len(walks), "steps": len(curve), "skipped": skipped, "below": below, "states": sorted(states),
            "transitions": len({t[:3] for t in transitions}), "edges": sorted(transitions), "curve": curve, "laws": laws,
            "basis": basis(sorted(transitions))}



# ---- reach: every scene of the repository built again by operations alone - no block text, no scene_put ----------------
# Each object is made by its kind's own creator (Create), its lines given by scene_set (Set: a line it has not got added
# whole, one it has key by key), then hung where it was written; its block read back must equal the scene's, ids aside.
# What fails names a hole of the basis: a kind with no creator, a line Set cannot give.
SCENES = ["examples/scenes/*.kscene", "data/assemblies/*.kscene", "tests/data/scene-format-*.kscene"]
MAKING = ["entity", "light", "camera", "force", "sequence", "group", "array", "joint", "wheel", "sensor", "driver",
          "battery", "controller"]  # each after what it hangs on
_SENSORS = []


def sensor_kinds(ed):
    """The sensor kinds the core makes, read from assembly_sensor's schema (a hand list fell behind: gnss), and encoder."""
    if not _SENSORS:
        args = next(o["args"] for o in ed.ops_list(families=["assembly"])["ops"] if o["name"] == "assembly_sensor")
        _SENSORS.extend(["encoder"] + re.findall(r"'([a-z_]+)'", " ".join(re.findall(r"kind: ([^,]*)", args))))
    return _SENSORS
UNPOSED = ("joint", "battery", "driver", "controller")  # hung by what they link, not by a parent


def words(line):
    return re.findall(r'"[^"]*"|\S+', line)


def blocks_of(text):
    """The object blocks of a scene's text: {kind, name, lines, id, parent}."""
    out, cur = [], None
    for line in text.splitlines():
        if line.startswith("  ") and cur is not None:
            cur["lines"].append(line.strip())
        elif line.strip() == "end" and cur is not None:
            out.append(cur), (cur := None)
        elif line and not line.startswith(("#", " ")) and words(line)[0] not in ("world", "physics"):
            cur = {"kind": words(line)[0], "name": words(line)[1], "lines": []}
    for b in out:
        b["id"], b["parent"] = key_of(b, "object", "id"), key_of(b, "object", "parent")
    return out


def line_of(b, part):
    return next((l for l in b["lines"] if l.split()[0] == part), "")


def key_of(b, part, key):
    w = words(line_of(b, part))
    return int(w[w.index(key) + 1]) if key in w[:-1] else 0


class Grammar:
    """The scene file's words as the core's schema has them: each part's keys, whether a lead names the line, its id places."""
    def __init__(self, ed):
        self.keys, self.lead, self.ids = {}, {}, {}
        for kind in (k["kind"] for k in ed.schema_list()["kinds"]):
            for part in ed.schema_get(kind=kind)["parts"]:
                at, lead = (kind, part["word"]), part.get("lead", "").split()
                self.keys[at] = [k["word"] for k in part["keys"]]
                self.lead[at] = bool(lead) and lead[0] != "nothing:"
                self.ids[at] = {k["word"] for k in part["keys"] if k.get("form", "").startswith("id")} | \
                    ({lead[0]} if len(lead) > 1 and lead[1].startswith("<id>") else set())

    def remap(self, kind, line, given):
        w = words(line)
        for i in range(1, len(w) - 1):
            if w[i] in self.ids.get((kind, w[0]), ()) and w[i + 1].isdigit() and w[i + 1] != "0":
                w[i + 1] = str(given.get(int(w[i + 1]), "?" + w[i + 1]))
        return w

    def head(self, kind, w):
        """How many words name the line: its part, and its lead's words up to the first key (drive rx, action grip axis)."""
        n = 1
        while self.lead.get((kind, w[0])) and n < len(w) and w[n] not in self.keys.get((kind, w[0]), ()):
            n += 1
        return n


def create(ed, b, given, folder, scene):
    """Create: the kind's own creator, told what it must be; the new id, or the creator's refusal in words."""
    k, par = b["kind"], given.get(b["parent"], 0)
    w = lambda part: words(line_of(b, part))  # noqa: E731
    after = lambda ws, key: ws[ws.index(key) + 1].strip('"')  # noqa: E731
    if k == "entity":
        shape = w("shape")
        model = os.path.join(folder, after(shape, "file")) if shape[1] == "mesh" else ""
        return ed.scene_import(file=os.path.normpath(model)) if os.path.exists(model) else ed.scene_add(shape="box" if model else shape[1])
    if k == "light":
        return ed.scene_add_light(kind=w("kind")[1])
    if k == "camera":
        return ed.scene_add_camera()
    if k == "force":
        shape = after(w("effect"), "shape")  # a torque turns the body it stands on: told it
        return ed.scene_add_force(shape=shape, mode=after(w("effect"), "mode"), **({"body": par} if par else {}))
    if k == "sequence":
        return ed.sequence_add()
    if k == "group":
        return ed.scene_group(ids=[given[c["id"]] for c in scene if c["parent"] == b["id"] and c["id"] in given])
    if k == "array":
        return ed.scene_array(ids=[given[key_of(b, "pattern", "template")]])
    if k == "joint":
        other = given.get(key_of(b, "link", "b"), 0)
        # a weld - no freedom of its own -, then each freedom its block has is a line Set adds
        return ed.assembly_joint(a=given[key_of(b, "link", "a")], b=other, type="weld", **({} if other else {"anchor": [0, 0, 0]}))
    if k == "wheel":
        # Encoders, drivers and batteries have their own blocks. Avoid creating a spare pack with the wheel.
        return ed.assembly_wheel(target=par, side="left", model="point", encoder=0, power=False)
    if k == "sensor":
        kind = next(l.split()[0] for l in b["lines"] if l.split()[0] in sensor_kinds(ed))
        if kind == "encoder":
            return ed.assembly_encoder(joint=par)
        if kind in ("wrench", "effort", "current"):
            return ed.assembly_sensor(joint=par, kind=kind)
        body = par or ed.scene_add(shape="box")["id"]  # one standing on its own: made on a stand, hung at the root, the stand gone
        r = ed.assembly_sensor(target=body, kind=kind, **({} if kind == "imu" else {"face": "+y"}))
        if not par:
            ed.scene_set_parent(ids=[r["id"]], parent=0), ed.scene_delete(ids=[body])
        return r
    if k == "driver":
        battery = key_of(b, "bridge", "battery")
        joint = given[key_of(b, "bridge", "joint")]
        dof = after(w("bridge"), "dof")
        # Each authored pack is allocated once, then shared only by its own drives.
        def power():
            if battery in given:
                return ed.assembly_power(joint=joint, battery=given[battery])
            return ed.assembly_power(joint=joint, new_battery=bool(battery))
        try:
            r = power()
        except ke.OperationError:  # an older scene keeps a driver on a joint whose motor was removed: wire it to a
            ed.assembly_drive(joint=joint, dof=dof, kind="dcmotor", voltage=12, resistance=1, constant=0.1)  # motor for a
            r = power()  # moment; the property pass gives the joint its authored drive back
            ed.assembly_drive(joint=joint, dof=dof, on=False)
        given.setdefault(battery, r["battery"])
        return {"id": r.get("driver", r.get("id"))}
    if k == "battery":
        return {"id": given[b["id"]]} if b["id"] in given else {"error": "made only with its driver"}
    if k == "controller":
        return ed.controller_add(name=b["name"].strip('"'))
    return {"error": "no creator"}


def set_lines(ed, grammar, b, n, given, objects, *, creating=False):
    """Set: each line of the block (its object line only when `objects`), as scene_set takes it; the refusals."""
    have = [words(l.strip()) for l in ed.scene_get(id=n)["text"].splitlines()[2:-1]]
    refused = []
    if b["kind"] == "sensor" and not objects and not line_of(b, "model") and any(h[0] == "model" for h in have):
        ed.scene_set(id=n, line="model", values=[""])
    for line in (l for l in b["lines"] if (l.split()[0] == "object") == objects):
        w = grammar.remap(b["kind"], line, given)
        # An entity can be a camera's aim point before that camera has an id.
        # Keyed properties also need their owners and fields to exist first.
        if creating and (w[0] == "target" or b["kind"] == "sequence"):
            continue
        if b["kind"] == "sequence" and w[0] == "field":
            field = {"ids": [int(w[2])], "line": w[4].strip('"'), "key": w[6].strip('"')}
            continue
        lead = grammar.head(b["kind"], w)
        name = w[:lead]
        alike = sum(1 for l in b["lines"] if words(l)[:lead] == words(line)[:lead])
        calls = []
        if b["kind"] == "sequence" and w[0] == "value":
            # Two tracks can have identical values at the same time. Address the owning field explicitly.
            end = w.index("interp") if "interp" in w else len(w)
            calls = [("sequence_key", dict(field, sequence=n, time=float(w[2]), values=list(map(float, w[4:end])),
                                           interp=w[end + 1] if end < len(w) else "linear"))]
        elif b["kind"] == "sensor" and w[0] in ("model", "spec"):  # a datasheet: its own operation
            calls = [("sensor_spec", {"sensor": n, "model": w[1].strip('"')} if w[0] == "model" else
                      {"sensor": n, "spec": {w[i]: float(w[i + 1]) for i in range(1, len(w) - 1, 2)}})]
        elif b["kind"] == "controller" and w[0] in ("action", "bind"):
            # The leading words identify the row, including which binding of an action.
            calls = [("scene_set", {"id": n, "line": " ".join(w), "values": []})]
        elif alike > 1:  # one of several alike - a track's keys, waypoints: the line names itself, added when absent
            calls = [("scene_set", {"id": n, "line": " ".join(w), "values": []})]
        elif not any(h[:lead] == name for h in have):  # a line it has not got: added whole
            calls = [("scene_set", {"id": n, "line": " ".join(name), "values": [v.strip('"') for v in w[lead:]]})]
        else:  # one it has: key by key
            keys, groups = grammar.keys.get((b["kind"], w[0]), []), []
            for v in w[lead:]:
                if v in keys and (not groups or groups[-1][1]):
                    groups.append((v, []))
                elif groups:
                    groups[-1][1].append(v.strip('"'))
            calls = [("scene_set", {"id": n, "line": " ".join(name), "key": k, "values": vs}) for k, vs in groups if k != "id"]
        for op, args in calls:
            try:
                getattr(ed, op)(**args)
            except Exception as e:  # noqa: BLE001 - a refusal is the finding
                refused.append(f"{b['kind']}.{w[0]}: {str(e)[:80]}")
    return refused


def reach(patterns=None):
    """Every scene of the repository built again by operations alone: per scene and per block whether it came back the
    same, and why not."""
    files = sorted(f for p in patterns or SCENES for f in __import__("glob").glob(os.path.join(ROOT, p)))
    out = {"scenes": [], "blocks": 0, "same": 0, "kinds": {}, "holes": {}}
    with ke.Scene() as scene:
        ed = scene.ed
        grammar = Grammar(ed)
        for f in files:
            ed.scene_open(file=f)  # the scene as this program writes it: words of older files in their present form
            source = blocks_of(ed.scene_get()["text"])
            world = ed.world_get()["text"]
            ed.scene_new()
            for o in ed.scene_list()["objects"]:
                ed.scene_remove(id=o["id"])
            if ed.scene_list()["objects"]:
                raise AssertionError("Reconstruction must start with an empty graph")
            ed.world_set(text=world)
            given, made, holes = {}, {}, []
            for kind in MAKING:
                for b in (x for x in source if x["kind"] == kind):
                    try:
                        r = create(ed, b, given, os.path.dirname(f), source)
                    except Exception as e:  # noqa: BLE001
                        r = {"error": str(e)}
                    if "error" in r:
                        holes.append(f"{kind}: {r['error'][:90]}")
                        continue
                    given[b["id"]] = made[b["id"]] = r["id"]
                    ed.scene_set(id=r["id"], line=kind, values=[b["name"].strip('"')])
                    holes += set_lines(ed, grammar, b, r["id"], given, False, creating=True)
            for b in (x for x in source if x["id"] in made):  # hung last, then the lines again: a new parent keeps the world pose
                if not b["parent"] and b["kind"] not in UNPOSED:
                    ed.scene_set_parent(ids=[made[b["id"]]], parent=0)
                holes += set_lines(ed, grammar, b, made[b["id"]], given, True) + set_lines(ed, grammar, b, made[b["id"]], given, False)
            same = 0
            for b in source:
                k = out["kinds"].setdefault(b["kind"], [0, 0])
                k[1] += 1
                want = [f"{b['kind']} {b['name']}"] + [" ".join(grammar.remap(b["kind"], l, given)) for l in b["lines"]]
                got = [" ".join(words(l)) for l in ed.scene_get(id=made[b["id"]])["text"].splitlines()[:-1]] if b["id"] in made else []
                if got == want:
                    same += 1
                    k[0] += 1
                elif got:
                    holes.append(f"{b['kind']} differs: " + " | ".join([x for x in got if x not in want][:1] + ["≠"] + [x for x in want if x not in got][:1])[:150])
            if ed.world_get()["text"] != world or len(ed.scene_list()["objects"]) != len(made):
                holes.append("unexpected world settings or extra objects after reconstruction")
            for h in holes:
                out["holes"][h] = out["holes"].get(h, 0) + 1
            out["scenes"].append({"file": os.path.relpath(f, ROOT), "blocks": len(source), "same": same})
            out["blocks"] += len(source)
            out["same"] += same
    return out


# ---- the axes: does every pair of edits on different properties commute? ----
NUMBER = re.compile(r"^-?\d+(\.\d+)?(e-?\d+)?$")


def variants(op, p, product):
    """The op's arguments with each value of each enum or flag of its schema: all their products (product), else one
    property changed at a time from args_for's - every value of every property is met."""
    base, props = args_for(op, p), op["schema"].get("properties", {})
    axes = {k: v["enum"] for k, v in props.items() if "enum" in v}
    axes.update({k: [True, False] for k, v in props.items() if v.get("type") == "boolean"})
    axes.update({k: p["words"][k] for k in props if k in p.get("words", {})})
    if product:
        out = [dict(base)]
        for k, values in axes.items():
            out = [dict(a, **{k: v}) for a in out for v in values]
    else:
        out = [base] + [dict(base, **{k: v}) for k, values in axes.items() for v in values if base.get(k) != v]
    return [a for i, a in enumerate(out) if a not in out[:i]]


def line_sets(ed, p):
    """scene_set of each number of each line of a free box: the command word's every property."""
    out = []
    for row in ed.scene_get(id=E(p))["lines"][1:]:
        for i in range(1, len(row) - 1):
            if row[0] != "object" and isinstance(row[i], str) and isinstance(row[i + 1], (int, float)):
                n = 0
                while i + 1 + n < len(row) and isinstance(row[i + 1 + n], (int, float)):
                    n += 1
                flag = row[i] in ("fixed", "visible", "locked", "fit", "kinematic", "trigger")
                out.append({"id": E(p), "line": row[0], "key": row[i],
                            "values": [1 - v if flag else round(v * 1.5 + 0.1, 4) for v in row[i + 1:i + 1 + n]]})
    return out


def footprint(base, text):
    """What an edit changed: (id, line, key) of a changed value, (id, line, '*') of a line come, gone or reshaped,
    (id, '*', '*') of a block gone, ('new', kind, '') of a block made."""
    def blocks(t):
        return {int(m.group(1)): b.splitlines() for b in re.split(r"(?<=\nend\n)", t) for m in [re.search(r"object id (\d+)", b)] if m}

    def rows(lines):
        out = {}
        for r in lines[1:]:
            w = r.split()
            out[w[0] + (" " + w[1] if w[0] in ("free", "limit", "drive", "dcmotor", "component") and len(w) > 1 else "")] = w
        return out
    a, b, out = blocks(base), blocks(text), set()
    for i in set(a) | set(b):
        if i not in b:
            out.add((i, "*", "*"))
        elif i not in a:
            out.add(("new", b[i][0].split()[0], ""))
        elif a[i] != b[i]:
            ra, rb = rows(a[i]), rows(b[i])
            for h in set(ra) | set(rb):
                if ra.get(h) == rb.get(h):
                    continue
                if h not in ra or h not in rb or len(ra[h]) != len(rb[h]):
                    out.add((i, h, "*"))
                    continue
                for k, (x, y) in enumerate(zip(ra[h], rb[h])):
                    if x != y:
                        out.add((i, h, next((w for w in reversed(ra[h][:k]) if not NUMBER.match(w)), "*")))
    return out


def overlap(f, g):
    """Whether two footprints touch the same property (a whole line or block meets all of its own)."""
    return any(x[0] == y[0] != "new" and ("*" in (x[1], y[1]) or (x[1] == y[1] and ("*" in (x[2], y[2]) or x[2] == y[2])))
               for x in f for y in g)


def unordered(text, made):
    """canonical, and what a made object gets by the order it came in masked too: its name's number, its free place and
    its colour from the palette - two creations in either order are the same two objects."""
    def mask(b):
        if not re.search(r"object id (%s)\b" % "|".join(map(str, made)), b):
            return b
        b = re.sub(r'^(\w+) "[^"]*"', r'\1 "#"', b)
        return re.sub(r"\b(position|color) -?[\d.e-]+ -?[\d.e-]+ -?[\d.e-]+", r"\1 #", b)
    return canonical("".join(mask(b) for b in re.split(r"(?<=\nend\n)", text)), made) if made else canonical(text, made)


def _pairs_worker(chunk):
    bench, out = Bench(), []
    for (a, aa), (b, ba) in chunk:
        seen, words = [], ""
        for first in ((a, aa), (b, ba)), ((b, ba), (a, aa)):
            for o, x in first:
                ok, err = bench.call(o, x)
                if INTERNAL.search(err) or err.startswith("TRANSPORT"):
                    words = err[:200]
            seen.append(bench.text())
            if not bench.back():
                bench.close()
                words, bench = words or "undo of the pair did not give the scene back", Bench()
        made = {int(i) for i in re.findall(r"object id (\d+)", seen[0] + seen[1])} - {int(i) for i in re.findall(r"object id (\d+)", bench.base)}
        out.append((unordered(seen[0], made) == unordered(seen[1], made), words, canonical(seen[0], made) == canonical(seen[1], made)))
    bench.close()
    return out


def _first(shape):
    global FIRST
    FIRST = shape


def axes(workers=10, shapes=SHAPES):
    """axes_once with each free shape first: the same probes on a box, a sphere, a cylinder, a cone and a plane."""
    out = {"singles": [], "variants": 0, "pairs": [], "laws": []}
    for shape in shapes:
        _first(shape)
        one = axes_once(workers)
        for k in ("singles", "pairs", "laws"):
            out[k] += [dict(x, shape=shape) for x in one[k]]
        out["variants"] += one["variants"]
    return out


def axes_once(workers=10):
    """One step: every product of each op's properties, under the laws (words, inverse). Two steps: every pair of one-
    property variants, both orders; a pair whose footprints do not meet must commute - one that does not is a hidden
    coupling of two axes."""
    import multiprocessing
    bench = Bench()
    p, laws, singles = bench.pools, [], []
    sets = line_sets(bench.ed, p)
    for op in bench.ops:
        extra = sets if op["name"] == "scene_set" else []
        for product in (True, False):
            for a in (variants(op, p, product) if op["name"] != "scene_set" else []) + (extra if not product else []):
                if any(s["op"] == op["name"] and s["args"] == a for s in singles):
                    continue
                ok, err = bench.call(op["name"], a)
                if INTERNAL.search(err) or err.startswith("TRANSPORT"):
                    laws.append({"law": "words", "ops": [op["name"]], "args": a, "detail": err[:200]})
                singles.append({"op": op["name"], "args": a, "ok": ok, "error": err[:160], "two": not product,
                                "footprint": sorted(map(list, footprint(bench.base, bench.text())), key=str) if ok else []})
                if not bench.back():
                    laws.append({"law": "inverse", "ops": [op["name"]], "args": a, "detail": "undo did not give the scene back"})
                    bench = Bench()
    bench.close()
    two = [s for s in singles if s["two"] and s["ok"] and s["footprint"]]
    jobs = [((x["op"], x["args"]), (y["op"], y["args"])) for i, x in enumerate(two) for y in two[i + 1:]]
    chunks = [jobs[k::workers * 4] for k in range(workers * 4)]
    with multiprocessing.Pool(workers, initializer=_first, initargs=(FIRST,)) as pool:
        done = pool.map(_pairs_worker, chunks)
    key = lambda op, a: op + json.dumps(a, sort_keys=True)  # noqa: E731
    found = {(key(*j[0]), key(*j[1])): r for c, d in zip(chunks, done) for j, r in zip(c, d)}
    prints = {key(s["op"], s["args"]): {tuple(f) for f in s["footprint"]} for s in two}
    switches = {o["name"] for o in bench.ops if "on" in o["schema"].get("properties", {})}
    click = lambda op, a: op in switches and "on" not in a  # noqa: E731 - a switch with no `on`: as a click, by the state
    pairs = []
    for (x, y) in jobs:
        commute, words, exact = found[(key(*x), key(*y))]
        if words:
            laws.append({"law": "pair", "ops": [x[0], y[0]], "args": [x[1], y[1]], "detail": words})
        pairs.append({"a": list(x), "b": list(y), "commute": commute, "exact": exact, "meet": overlap(prints[key(*x)], prints[key(*y)]),
                      "click": click(*x) or click(*y)})
    return {"singles": singles, "variants": len(two), "pairs": pairs, "laws": laws}


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("--sample", type=int, help="this many pairs at random instead of all")
    a.add_argument("--json", help="write the results here")
    a.add_argument("--walk", type=int, nargs="?", const=1, metavar="ROUNDS",
                   help="the automaton instead: ROUNDS covers of walks, each covering every ordered triple of actions")
    a.add_argument("--reach", action="store_true", help="every scene of the repository built again by operations alone")
    a.add_argument("--axes", action="store_true", help="every product of each edit's properties, every pair of variants: hidden couplings")
    a.add_argument("--poison", nargs="?", const="law", choices=("law", "huge"),
                   help="every number field of every operation given infinity and NaN (huge: numbers held but no world means)")
    a.add_argument("scenes", nargs="*", help="scene paths or glob patterns for --reach (default: repository examples and fixtures)")
    args = a.parse_args(argv)
    if args.scenes and not args.reach:
        a.error("scene paths require --reach")
    began = time.monotonic()
    if args.reach:
        r = reach(args.scenes)
        if not r["scenes"]:
            a.error("no scenes matched")
        whole = sum(1 for x in r["scenes"] if x["same"] == x["blocks"])
        print(f"Сцен собрано операциями один в один: {whole} из {len(r['scenes'])}; блоков: {r['same']} из {r['blocks']}; "
              f"{time.monotonic() - began:.0f} с")
        for kind, (same, n) in sorted(r["kinds"].items(), key=lambda x: x[1][0] - x[1][1]):
            print(f"  {kind:10} {same:3} из {n:3}")
        print("Дыры базиса:")
        for h, n in sorted(r["holes"].items(), key=lambda x: -x[1])[:25]:
            print(f"  {n:3} {h}")
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(r, f, ensure_ascii=False, indent=1)
        return int(bool(r["holes"] or r["blocks"] != r["same"]))
    if args.poison:
        r = poison(POISON if args.poison == "law" else HUGE)
        print(f"Операций: {r['ops']}; вызовов с ядом: {r['calls']}, приняли яд как число: {r['accepted']}; {time.monotonic() - began:.0f} с")
        print(f"Законы нарушены: {len(r['laws'])}")
        for l in r["laws"][:60]:
            print(f"  {l['law']}: {l['ops'][0]}.{l['field']} = {l['value']} — {l['detail']}")
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(r, f, ensure_ascii=False, indent=1)
        return len(r["laws"])
    if args.axes:
        r = axes()
        coupled = [x for x in r["pairs"] if not x["meet"] and not x["commute"] and not x["click"]]
        clicks = sum(1 for x in r["pairs"] if not x["meet"] and not x["commute"] and x["click"])
        print(f"Один шаг: вариантов {len(r['singles'])}, выполнились {sum(s['ok'] for s in r['singles'])}; "
              f"два шага: вариантов {r['variants']}, пар {len(r['pairs'])}; {time.monotonic() - began:.0f} с")
        print(f"Разные свойства и переставляются: {sum(1 for x in r['pairs'] if not x['meet'] and x['commute'])}; "
              f"одно свойство: {sum(1 for x in r['pairs'] if x['meet'])}; переключатель без on (щелчок): {clicks}; скрытые связи: {len(coupled)}")
        print(f"  из переставляющихся расходятся только тем, что объект берёт от порядка (имя с номером, место, цвет): "
              f"{sum(1 for x in r['pairs'] if not x['meet'] and x['commute'] and not x['exact'])}")
        for shape in SHAPES:
            mine = [x for x in r["pairs"] if x["shape"] == shape]
            print(f"  цель — {shape}: пар {len(mine)}, скрытых связей {sum(1 for x in mine if not x['meet'] and not x['commute'] and not x['click'])}")
        hist = {}
        for x in coupled:
            k = " · ".join(sorted((x["a"][0], x["b"][0])))
            hist[k] = hist.get(k, 0) + 1
        for k, n in sorted(hist.items(), key=lambda t: -t[1])[:40]:
            print(f"  {n:4} {k}")
        print(f"Законы нарушены: {len(r['laws'])}")
        for l in r["laws"][:20]:
            print(f"  {l['law']}: {' · '.join(l['ops'])} — {l['detail']}")
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(r, f, ensure_ascii=False, indent=1)
        return len(r["laws"])
    if args.walk:
        r = walk(args.walk)
        print(f"Действий: {len(r['actions'])}; проходов: {r['walks']} (каждая упорядоченная тройка действий — в одном из них); "
              f"шагов: {r['steps']}, неприменимых: {r['skipped']}; {time.monotonic() - began:.0f} с")
        tail = r["curve"][-len(r["curve"]) // 4:] if r["curve"] else []
        print(f"Классов состояний: {len(r['states'])}; переходов «класс, действие, исход»: {r['transitions']}; "
              f"за последнюю четверть шагов новых классов: {tail[-1][1] - tail[0][1] if tail else 0}, переходов: {tail[-1][2] - tail[0][2] if tail else 0}")
        print("Наименьший набор действий, который доводит до всех встреченных классов: " + ", ".join(f"{n} (+{g})" for n, g in r["basis"]))
        print(f"Проходов, отменивших и шаги самой сцены (их отмена всего прохода не проверяет): {r['below']}")
        print(f"Законы нарушены: {len(r['laws'])}")
        for l in r["laws"][:30]:
            print(f"  {l['law']}: {' · '.join(l['ops'])} — {l['detail']}")
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(r, f, ensure_ascii=False, indent=1)
        return len(r["laws"])
    r = run(args.sample)
    usable = [n for n, s in r["singles"].items() if s["ok"]]
    print(f"Операций правки: {len(r['ops'])}, выполнились на сцене: {len(usable)}; пар: {r['pairs']}; {time.monotonic() - began:.0f} с")
    refused = {n: s["error"][:110] for n, s in r["singles"].items() if not s["ok"]}
    if refused:
        print("Отказали с аргументами из схемы (нужен рецепт):")
        for n, e in refused.items():
            print(f"  {n}: {e}")
    c = r["commute"]
    print(f"Коммутируют: {sum(c.values())} пар из {len(c)}")
    print(f"Законы нарушены: {len(r['laws'])}")
    for l in r["laws"][:30]:
        print(f"  {l['law']}: {' · '.join(l['ops'])} — {l['detail']}")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(r, f, ensure_ascii=False, indent=1)
    return len(r["laws"])


if __name__ == "__main__":
    sys.exit(main())
