#!/usr/bin/env python3
"""A client of the Kinetica editor's API (only the Python standard library).

The editor started with ``--api <port>`` serves its operations (editor/EditorOps.h) on 127.0.0.1 as
JSON lines. Every button of the editor, its magnet and this client call the same operations::

    from ke_editor import Editor, launch
    launch()                                  # build/kinetica --api 47801, if it is not running yet
    ed = Editor()                             # 127.0.0.1, port from KE_EDITOR_PORT or 47801
    ed.scene_new()
    base = ed.scene_put(block='entity "База"\\n  shape box size 0.3 0.1 0.3 position 0 0.5 0'
                              ' rotation 0 0 0 color 0.6 0.6 0.6\\n  rigid density 1000 fixed 1\\nend\\n')["id"]
    arm = ed.assembly_attach(target=base, face="+y", joint="hinge", axis=0)
    ed.sim_step(frames=60)["joints"]          # the hinge's angle after a second
    ed.view_screenshot(file="/tmp/arm.png")

From the shell: ``python3 tools/ke_editor.py [--port N] <op> ['{"json": "args"}']`` prints the answer;
``python3 tools/ke_editor.py ops_list`` names every operation.
"""
import contextlib
import json
import os
import socket
import subprocess
import sys
import time

EDITOR_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(EDITOR_DIR, "clients", "python"))  # the kinetica package: next to tools/ in the sources and in a release
from kinetica.client import DEFAULT_PORT, Client, OperationError as EditorError  # noqa: E402,F401


class Editor(Client):
    """One connection to a running editor; any operation is a method: ``ed.scene_list()``."""

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda **args: self.call(name, **args)


def reachable(port=DEFAULT_PORT):
    """Whether an editor answers on the port."""
    try:
        socket.create_connection(("127.0.0.1", port), timeout=0.5).close()
        return True
    except OSError:
        return False


def binary():
    """The editor's program: KE_EDITOR_BIN, else where it stands beside these tools - a build of the source tree
    (build/kinetica), a release for Windows (kinetica.exe beside tools/), Linux (the bundle's own launcher two folders up)
    or macOS (Contents/MacOS/kinetica)."""
    if os.environ.get("KE_EDITOR_BIN"):
        return os.environ["KE_EDITOR_BIN"]
    for where in (("build", "kinetica"), ("build", "Release", "kinetica.exe"), ("kinetica.exe",), ("..", "..", "kinetica"),
                  ("..", "MacOS", "kinetica"), ("kinetica",)):
        path = os.path.normpath(os.path.join(EDITOR_DIR, *where))
        if os.path.isfile(path):
            return path
    raise FileNotFoundError(f"no Kinetica program beside {EDITOR_DIR}: install it (install.sh, install.ps1) or set KE_EDITOR_BIN")


def launch(port=DEFAULT_PORT, scene=None, display=None, wait=60.0):
    """Starts the editor (binary()) with --api (unless one already answers on the port) and waits for it."""
    if reachable(port):
        return None
    cmd = [binary(), "--api", str(port)]
    if scene:
        cmd += ["--scene", scene]
    env = dict(os.environ)
    env.setdefault("DISPLAY", display or ":0")
    proc = subprocess.Popen(cmd, cwd=EDITOR_DIR, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)
    deadline = time.time() + wait
    while time.time() < deadline:
        if reachable(port):
            return proc
        if proc.poll() is not None:
            raise RuntimeError(f"the editor exited with code {proc.returncode}")
        time.sleep(0.2)
    raise TimeoutError(f"the editor did not open port {port} within {wait} s")


@contextlib.contextmanager
def hidden(port=0, plugins=None, ready=(), env=None, wait=60.0):
    """A hidden editor (--agent-eval: it shows nothing) for a check, closed at the end: `with hidden() as ed: ...`.
    port 0: a free one. plugins: a folder of plugins (KE_PLUGINS); ready: the plugins' names that must run before it
    is given (a plugin that restarts itself inside ROS 2 takes a while). env: more of the environment - ROS_DOMAIN_ID,
    say, so that a hidden window never talks to the visible one's ROS 2."""
    if not port:
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
    environ = dict(os.environ, **(env or {}))
    if plugins:
        environ["KE_PLUGINS"] = plugins
    proc = subprocess.Popen([binary(), "--agent-eval", "--api", str(port)], cwd=EDITOR_DIR, env=environ,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
    try:
        deadline = time.time() + wait
        while not reachable(port):
            if proc.poll() is not None or time.time() > deadline:
                raise RuntimeError(f"the hidden editor did not open port {port}")
            time.sleep(0.2)
        ed = Editor(port=port)
        while ready:  # each named plugin running with its commands (a plugin answers only once it has them)
            running = {p["name"] for p in ed.plugin_list()["plugins"] if p.get("state") == "работает" and p.get("commands")}
            if set(ready) <= running:
                break
            if time.time() > deadline:
                raise RuntimeError(f"plugins not running: {sorted(set(ready) - running)}")
            time.sleep(0.5)
        yield ed
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()


def main(argv):
    port = DEFAULT_PORT
    if len(argv) > 2 and argv[1] == "--port":
        port, argv = int(argv[2]), argv[:1] + argv[3:]
    if len(argv) < 2:
        print(__doc__)
        return 2
    args = json.loads(argv[2]) if len(argv) > 2 else {}
    try:
        print(json.dumps(Editor(port=port).call(argv[1], **args), ensure_ascii=False, indent=1))
    except (EditorError, OSError) as e:
        print(e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
