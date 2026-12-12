"""How often scene_suggest guesses the step after a shape, measured on the edit journal (src/scene/Suggest.h holds the rules).

Each session of the journal (<app data>/ops-journal.jsonl, or the file given) is replayed through kinetica-core the way
journal_restore replays it: from each snapshot its scene, then the core's edits in order (what played is skipped).
After every shape made by scene_add the tool asks scene_suggest {id, count: 3} and holds the guesses against the next
edit of the same hand: a hit when it is the guessed call - the same role made, or the next shape of its form within
1 cm of the guess - the first guess (top-1) or any of the three (top-3). Counted by hand: a person (ui), an agent
(api), a plugin; and by rule, its share - how often its guess, shown first, was the step made (Suggestion::share). An edit that does not replay (the window's ids, a file gone) is counted too; it is still held against
the guess by its arguments.

And how often an edit was a mistake: undone at once - the same hand's next edit is edit_undo -, by hand and operation; no
replay needed. A tool whose edits are often undone at once is one people get wrong.

    python3 tools/suggest_eval.py [journal.jsonl] [--json out.json]
"""
import argparse
import collections
import json
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "clients", "python"))
from kinetica.client import OperationError  # noqa: E402
from kinetica.core import Core  # noqa: E402

JOURNAL = os.environ.get("KE_JOURNAL") or os.path.expanduser("~/.local/share/Kinetica/Kinetica/ops-journal.jsonl")


def sessions(path):
    by = collections.OrderedDict()
    with open(path, encoding="utf-8") as f:
        for raw in f:
            try:
                row = json.loads(raw)
            except ValueError:
                continue
            if row.get("s"):
                by.setdefault(row["s"], []).append(row)
    return by


def position(block):
    """The centre of the shape a scene_get answer describes (its shape line: ... position x y z ...)."""
    for line in block.get("lines", []):
        if line and line[0] == "shape" and "position" in line:
            k = line.index("position")
            return line[k + 1:k + 4]
    return None


def who(src):
    return "plugin" if str(src).startswith("plugin:") else src if src in ("ui", "api") else "other"


def same(guess, op, args, at):
    """Whether a guess is the call made: the same operation, role and switch, or shape and place within 1 cm (ids aside:
    the replay's ids may differ from the window's)."""
    if guess["op"] != op:
        return False
    g = guess["args"]
    if op == "scene_role":
        return g.get("role") == args.get("role") and g.get("on", True) == args.get("on", True)
    return op == "scene_add" and g.get("shape") == args.get("shape") and at is not None and math.dist(g["position"], at) < 0.01


def evaluate(path):
    core = Core()
    edits = {op["name"] for op in core.call("ops_list")["ops"] if op.get("kind") == "edit"}
    tally = collections.defaultdict(lambda: collections.Counter())
    with tempfile.TemporaryDirectory() as tmp:
        for session, rows in sessions(path).items():
            if not any(r.get("op") == "scene_add" for r in rows):
                continue
            opened, playing, pending, whole = False, False, {}, {}  # pending: by who, the guesses after their last shape; whole: print -> scene
            for row in rows:
                op, args = row.get("op"), {k: v for k, v in (row.get("args") or {}).items() if not k.startswith("_")}
                if op == "journal_snapshot" and args.get("sha"):
                    whole[args["sha"]] = args.get("scene", "")
                if op in ("journal_snapshot", "journal_same"):  # journal_same: the same scene as the whole snapshot of its print
                    scene = os.path.join(tmp, "snapshot.kscene")
                    with open(scene, "w", encoding="utf-8") as f:
                        f.write(args.get("scene", "") if op == "journal_snapshot" else whole.get(args.get("sha"), ""))
                    try:
                        core.call("scene_open", file=scene)
                        opened, playing = True, False
                    except OperationError:
                        opened = False
                    pending = {}
                    continue
                if op == "sim_play" or (op == "sim_step" and row.get("ok")):
                    playing = True
                if op == "sim_stop":
                    playing = False
                if not opened or playing or not row.get("ok") or op not in edits:
                    continue
                group = who(row.get("src"))
                t = tally[group]
                try:
                    made = core.call(op, **args)
                except OperationError:
                    t["not replayed"] += 1
                    made = {}
                at = position(core.call("scene_get", id=made["id"])) if op == "scene_add" and made.get("id") else None
                guesses = pending.pop(group, None)
                if guesses is not None:  # the step right after a shape, against what was guessed
                    t["after a shape"] += 1
                    if guesses:
                        t["first " + guesses[0]["note"]] += 1
                    hit = next((k for k, g in enumerate(guesses) if same(g, op, args, at)), -1)
                    if hit >= 0:
                        t["top-3"] += 1
                        t["top-1"] += hit == 0
                        if hit == 0:
                            t["first-hit " + guesses[0]["note"]] += 1
                        t["by " + guesses[hit]["note"]] += 1
                if op == "scene_add" and made.get("id") and not args.get("file"):
                    pending[group] = core.call("scene_suggest", id=made["id"], count=3)["ops"]
    core.close()
    return {k: dict(v) for k, v in tally.items()}


def undone(path, edits):
    """By hand: each operation's edits made, and those undone at once (the hand's next edit is edit_undo)."""
    made, back = collections.defaultdict(collections.Counter), collections.defaultdict(collections.Counter)
    for rows in sessions(path).values():
        last = {}  # by hand, its last edit not yet followed by another
        for row in rows:
            op, group = row.get("op"), who(row.get("src"))
            if op == "edit_undo":
                if last.get(group):
                    back[group][last.pop(group)] += 1
                continue
            if op in edits and row.get("ok"):
                made[group][op] += 1
                last[group] = op
    return {g: {"made": dict(made[g]), "undone": dict(back[g])} for g in made}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("journal", nargs="?", default=JOURNAL)
    parser.add_argument("--json")
    a = parser.parse_args()
    result = evaluate(a.journal)
    core = Core()
    mistakes = undone(a.journal, {op["name"] for op in core.call("ops_list")["ops"] if op.get("kind") == "edit"} - {"edit_undo", "edit_redo"})
    core.close()
    for group, t in sorted(result.items()):
        n = t.get("after a shape", 0)
        if n:
            print(f"{group:7} steps after a shape {n:4}  top-1 {t.get('top-1', 0) / n:6.1%}  top-3 {t.get('top-3', 0) / n:6.1%}  "
                  f"not replayed {t.get('not replayed', 0)}")
            for k, first in sorted(t.items()):  # each rule's share: how often its guess, shown first, was the step made
                if k.startswith("first "):
                    rule = k[6:]
                    met = t.get("first-hit " + rule, 0)
                    print(f"          {rule:10} shown first {first:4}  met {met:4}  share {met / first:6.1%}")
    print("undone at once (the same hand's next edit is edit_undo):")
    for group, m in sorted(mistakes.items()):
        n, back = sum(m["made"].values()), m["undone"]
        worst = ", ".join(f"{op} {k}/{m['made'][op]}" for op, k in sorted(back.items(), key=lambda kv: -kv[1])[:5])
        print(f"{group:7} edits {n:6}  undone {sum(back.values()):4} ({sum(back.values()) / max(n, 1):5.1%})  {worst}")
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump({"guesses": result, "undone": mistakes}, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
