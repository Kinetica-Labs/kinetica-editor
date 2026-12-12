"""tools/project_state.py's sensors and verdict, on a journal written here and facts made up: a session closed, one fallen,
one still running (this process); red, yellow and green as the rules say. No git, gh or editor is asked."""
import datetime
import json
import os
import tempfile
import unittest

import project_state as ps

NOW = datetime.datetime(2026, 12, 12, 4, 0, tzinfo=datetime.timezone.utc)


def row(session, op, minutes_ago, **extra):
    t = (NOW - datetime.timedelta(minutes=minutes_ago)).strftime("%Y-%m-%dT%H:%M:%S.000Z")
    return json.dumps(dict({"args": {}, "ok": True, "op": op, "s": session, "src": "journal", "t": t}, **extra)) + "\n"


def facts(**over):
    base = {"ci": {"status": "completed", "conclusion": "success", "on_head": True}, "map": {"layers": 0, "budgets": 0, "readers": 0},
            "journal": {"hours": 24, "sessions": 1, "fell": [], "running": [], "failed_ops": 0}, "disk_free_gb": 50.0,
            "editor": {"branch": "dev", "head": "x", "dirty": 0, "unpushed": 0}, "plugins": None}
    base.update(over)
    return base


class ProjectState(unittest.TestCase):
    def test_sessions_closed_fallen_running(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "journal.jsonl")
            with open(path, "w") as f:
                f.write(row("20261210T000000000-1", "session_start", 60 * 30))  # two days before: out of the day
                f.write(row("20261212T010000000-11", "session_start", 170) + row("20261212T010000000-11", "session_end", 160))
                f.write(row("20261212T020000000-999999999", "session_start", 100) + row("20261212T020000000-999999999", "sim_play", 90))
                f.write(row(f"20261212T030000000-{os.getpid()}", "session_start", 30) + row(f"20261212T030000000-{os.getpid()}", "scene_set", 5, ok=False))
            j = ps.journal_state(path, hours=24, now=NOW)
        self.assertEqual(j["sessions"], 3)
        self.assertEqual(j["fell"], ["20261212T020000000-999999999"])  # no session_end, its process gone: a crash
        self.assertEqual(j["running"], [f"20261212T030000000-{os.getpid()}"])  # no end yet, but alive: open
        self.assertEqual(j["failed_ops"], 1)

    def test_verdicts(self):
        self.assertEqual(ps.verdict(facts())[0], "green")
        self.assertEqual(ps.verdict(facts(editor={"branch": "dev", "head": "x", "dirty": 2, "unpushed": 0}))[0], "yellow")
        self.assertEqual(ps.verdict(facts(ci={"status": "in_progress", "conclusion": "", "on_head": True}))[0], "yellow")
        self.assertEqual(ps.verdict(facts(ci={"status": "completed", "conclusion": "failure", "on_head": True}))[0], "red")
        self.assertEqual(ps.verdict(facts(map={"layers": 1, "budgets": 0, "readers": 0}))[0], "red")
        self.assertEqual(ps.verdict(facts(disk_free_gb=2.0))[0], "red")
        level, words, _ = ps.verdict(facts(journal={"hours": 24, "sessions": 2, "fell": ["s-1"], "running": [], "failed_ops": 0}))
        self.assertEqual(level, "red")
        self.assertIn("оборвалось", words)


if __name__ == "__main__":
    unittest.main()
