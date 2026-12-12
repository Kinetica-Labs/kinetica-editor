"""The project's scoreboard: one verdict - green, yellow or red - from its sensors, so a person reads the state at a glance
instead of asking for it: CI on the head of dev, the rules of the project map (tools/project_map.py), the window's sessions
of the last day that ended without closing (fell or were killed: the journal's session_end is missing), the free disk, and
what is not committed or not pushed in the editor and in kinetica-plugins beside it.

    python3 tools/project_state.py              # the verdict and its lines
    python3 tools/project_state.py --json       # the same as data
    python3 tools/project_state.py --card       # and as a card in the running editor (view_draw, port 47801)
    python3 tools/project_state.py --card --watch 300   # the card kept fresh every 5 minutes

Red: CI failed on the head, a rule of the map broken, a session fell in the last day, under 5 GB free. Yellow: work under
way - CI running or behind the head, something not committed or not pushed. Green: none of that."""
import argparse
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLUGINS = os.path.join(os.path.dirname(ROOT), "kinetica-plugins")
JOURNAL = os.environ.get("KE_JOURNAL") or os.path.expanduser("~/.local/share/Kinetica/Kinetica/ops-journal.jsonl")
LOW_DISK_GB = 5.0
TIME, SESSION = re.compile(rb'"t":\s*"([^"]{19})'), re.compile(rb'"s":\s*"([^"]*)"')  # a row's time and session, in a line of any spacing


def run(args, cwd=ROOT):
    try:
        p = subprocess.run(args, cwd=cwd, capture_output=True, text=True, timeout=60)
        return p.stdout.strip() if p.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def git_state(repo):
    """Branch, files changed and not committed, commits not pushed to its upstream; None when it is not a repository."""
    if not os.path.isdir(os.path.join(repo, ".git")):
        return None
    status = run(["git", "status", "--porcelain"], repo)
    ahead = run(["git", "rev-list", "--count", "@{u}..HEAD"], repo)
    return {"branch": run(["git", "branch", "--show-current"], repo), "head": run(["git", "rev-parse", "HEAD"], repo),
            "dirty": len(status.splitlines()) if status else 0, "unpushed": int(ahead) if ahead and ahead.isdigit() else 0}


def ci_state(head):
    """The last CI run on dev: its state and whether it ran the head; None without gh."""
    out = run(["gh", "run", "list", "--branch", "dev", "--limit", "1", "--json", "headSha,status,conclusion"])
    if not out:
        return None
    runs = json.loads(out)
    if not runs:
        return None
    r = runs[0]
    return {"status": r["status"], "conclusion": r.get("conclusion") or "", "on_head": r["headSha"] == head}


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except (OSError, ValueError):
        return False


def tail_lines(path, since):
    """The journal's rows from its end back to `since` (ISO time), newest first: a gigabyte is not read for one day."""
    with open(path, "rb") as f:
        f.seek(0, os.SEEK_END)
        end, rest = f.tell(), b""
        while end > 0:
            start = max(0, end - (8 << 20))
            f.seek(start)
            block = f.read(end - start) + rest
            lines = block.split(b"\n")
            rest, whole = (lines[0], lines[1:]) if start > 0 else (b"", lines)
            for line in reversed(whole):
                if not line.strip():
                    continue
                m = TIME.search(line)
                t = m.group(1).decode("ascii", "replace") if m else ""
                if t and t < since:
                    return
                yield line
            end = start


def journal_state(path=JOURNAL, hours=24, now=None):
    """The window's sessions of the last hours: how many, which ended without closing (no session_end, its process gone)."""
    if not os.path.isfile(path):
        return None
    now = now or datetime.datetime.now(datetime.timezone.utc)
    since = (now - datetime.timedelta(hours=hours)).strftime("%Y-%m-%dT%H:%M:%S")
    seen, closed, failed = {}, set(), 0
    for line in tail_lines(path, since):
        if b'"journal_snapshot"' in line[:200]:  # a whole scene: only its session counts
            m = SESSION.search(line)
            s = m.group(1).decode("utf-8", "replace") if m else ""
            seen.setdefault(s, None)
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        s = r.get("s", "")
        seen.setdefault(s, r.get("op"))
        if r.get("op") == "session_end":
            closed.add(s)
        failed += r.get("ok") is False
    pid = lambda s: int(s.rsplit("-", 1)[1]) if s.rsplit("-", 1)[-1].isdigit() else -1  # noqa: E731 - the id ends in its pid
    fell = sorted(s for s in seen if s and s not in closed and not alive(pid(s)))
    running = sorted(s for s in seen if s and s not in closed and alive(pid(s)))
    return {"hours": hours, "sessions": len(seen), "fell": fell, "running": running, "failed_ops": failed}


def map_state():
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    import project_map
    m = project_map.build()
    return {k: len(v) for k, v in m["rules"].items()}


def gather():
    editor, plugins = git_state(ROOT), git_state(PLUGINS)
    free = shutil.disk_usage(os.path.expanduser("~")).free / 1e9
    return {"editor": editor, "plugins": plugins, "ci": ci_state(editor["head"] if editor else None),
            "map": map_state(), "journal": journal_state(), "disk_free_gb": round(free, 1)}


def verdict(f):
    """(level, words, lines): red, yellow or green, a sentence, and a line a sensor."""
    red, yellow, lines = [], [], []
    ci = f.get("ci")
    if ci is None:
        yellow.append("CI не прочитан (gh)")
    elif ci["status"] != "completed":
        yellow.append("CI идёт")
    elif ci["conclusion"] != "success":
        red.append(f"CI: {ci['conclusion']}")
    elif not ci["on_head"]:
        yellow.append("CI не на последнем коммите")
    lines.append("CI: " + ("нет данных" if ci is None else ("идёт" if ci["status"] != "completed" else ci["conclusion"]) +
                           ("" if ci["on_head"] else " (не на последнем коммите)")))
    broken = sum(f["map"].values())
    if broken:
        red.append(f"правил карты нарушено: {broken}")
    lines.append(f"карта проекта: слои {f['map']['layers']}, бюджеты {f['map']['budgets']}, без читателя {f['map']['readers']}")
    j = f.get("journal")
    if j:
        if j["fell"]:
            red.append(f"окно оборвалось без закрытия: {len(j['fell'])}")
        lines.append(f"окно за {j['hours']} ч: сессий {j['sessions']}, оборвались {len(j['fell'])}, открыто {len(j['running'])}, "
                     f"отказов операций {j['failed_ops']}")
    if f["disk_free_gb"] < LOW_DISK_GB:
        red.append(f"диска свободно {f['disk_free_gb']} ГБ")
    lines.append(f"диск: свободно {f['disk_free_gb']} ГБ")
    for name, g in (("редактор", f["editor"]), ("плагины", f["plugins"])):
        if not g:
            continue
        if g["dirty"] or g["unpushed"]:
            yellow.append(f"{name}: не закоммичено {g['dirty']}, не отправлено {g['unpushed']}")
        lines.append(f"{name} ({g['branch']}): не закоммичено {g['dirty']}, не отправлено {g['unpushed']}")
    if red:
        return "red", "Есть красное: " + "; ".join(red), lines
    if yellow:
        return "yellow", "Не проиграли, работа идёт: " + "; ".join(yellow), lines
    return "green", "Не проиграли: всё зелёное", lines


COLOURS = {"green": [0.30, 0.85, 0.45], "yellow": [0.98, 0.78, 0.25], "red": [0.95, 0.30, 0.28]}


def card(level, words, lines, port):
    """The verdict as a card in the editor's view, bottom left (screen words stand at place, lines up from it): view_draw by the key project_state."""
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    from ke_editor import Editor
    stamp = datetime.datetime.now().strftime("%H:%M")
    ed = Editor(port=port)
    try:
        ed.view_draw(key="project_state", text="\n".join([words, ""] + lines), space="screen", place=[0.012, 0.965],
                     title=f"Состояние проекта · {stamp}", colour=[0.92, 0.93, 0.95], stroke=COLOURS[level],
                     background=[0.08, 0.09, 0.11, 0.86])
    finally:
        ed.close()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--json", action="store_true", help="the sensors and the verdict as data")
    p.add_argument("--card", action="store_true", help="also as a card in the running editor")
    p.add_argument("--port", type=int, default=47801, help="the editor's API port for --card")
    p.add_argument("--watch", type=float, default=0, metavar="SECONDS", help="again every SECONDS, until stopped")
    a = p.parse_args(argv)
    while True:
        facts = gather()
        level, words, lines = verdict(facts)
        print(json.dumps(dict(facts, level=level, verdict=words), ensure_ascii=False, indent=1) if a.json
              else "\n".join([words] + ["  " + l for l in lines]), flush=True)
        if a.card:
            try:
                card(level, words, lines, a.port)
            except OSError as e:
                print(f"карточка: редактор на порту {a.port} не отвечает ({e})", file=sys.stderr)
        if not a.watch:
            return 0 if level != "red" else 1
        time.sleep(a.watch)


if __name__ == "__main__":
    sys.exit(main())
