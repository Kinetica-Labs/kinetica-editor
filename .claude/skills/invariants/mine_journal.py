"""Temporal invariants of the ops journal by Synoptic's three kinds (Beschastnikh et al., FSE 2011), a trace = one window
session; kept only with Daikon's justification (Ernst et al., TSE 2001): enough support that the rule could not hold by
chance. Usage: python3 mine_journal.py [journal] [--support 30] [--show a,b] - the method is in SKILL.md beside it."""
import argparse, collections, json, os

p = argparse.ArgumentParser()
p.add_argument("journal", nargs="?", default=os.path.expanduser("~/.local/share/Kinetica/Kinetica/ops-journal.jsonl"))
p.add_argument("--support", type=int, default=30, help="sessions a rule must be seen in")
p.add_argument("--show", help="a,b: print the sessions violating a rule about a and b")
a = p.parse_args()

traces, cur, rows, no_ok = [], [], 0, 0
with open(a.journal, "rb") as f:
    for line in f:
        rows += 1
        r = json.loads(line)
        no_ok += "ok" not in r
        op = r.get("op")
        if op == "session_start" and cur:
            traces.append(cur); cur = []
        if op not in ("session_start", "session_end"):
            if r.get("ok"):
                cur.append((op, r.get("t", "")[:19]))
        else:
            cur.append((op, r.get("t", "")[:19]))
        if op == "session_end":
            traces.append(cur); cur = []
if cur:
    traces.append(cur)
print(f"rows {rows}; without ok {no_ok}; sessions {len(traces)}")

seen = collections.Counter(o for t in traces for o in {x[0] for x in t})
common = sorted(o for o, n in seen.items() if n >= a.support and o not in ("session_start", "session_end"))
viol = {k: collections.defaultdict(list) for k in ("AFby", "NFby", "AP")}
for t in traces:
    ops = [x[0] for x in t]
    first, last = {}, {}
    for i, o in enumerate(ops):
        first.setdefault(o, i); last[o] = i
    for x in common:
        for y in common:
            if x == y:
                continue
            if x in first and not (y in last and last[y] > last[x]):
                viol["AFby"][x, y].append(t)  # after the last x no y
            if x in first and y in last and last[y] > first[x]:
                viol["NFby"][x, y].append(t)  # some y after an x
            if y in first and not (x in first and first[x] < first[y]):
                viol["AP"][x, y].append(t)  # a y with no x before it
for kind, base in (("AFby", 0), ("NFby", 0), ("AP", 1)):
    rules = []
    for x in common:
        for y in common:
            n = seen[(x, y)[base]] if x != y else 0
            v = len(viol[kind][x, y])
            if n >= a.support and v <= max(1, n // 100):
                rules.append((v, -n, x, y))
    print(f"\n{kind}: {len(rules)} rules (support >= {a.support} sessions, violated in <= 1 %)")
    for v, n, x, y in sorted(rules)[:20]:
        print(f"  {x} -> {y}: support {-n}, violated {v}")
if a.show:
    x, y = a.show.split(",")
    for kind in viol:
        for t in viol[kind].get((x, y), [])[:5]:
            print(f"\n{kind} {x}->{y} violated in the session of {t[0][1]} (ended: {t[-1][0] == 'session_end'}):",
                  " ".join(o for o, _ in t[-8:]))
