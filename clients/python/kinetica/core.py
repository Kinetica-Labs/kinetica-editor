"""The transport to the windowless host: the program ``kinetica-core`` started as a child process, one JSON line in
and one out on its pipes (``{"id": n, "op": name, "args": {...}}`` / ``{"id": n, "result": {...}}``), the same
operations as the editor's server. ``Core.call`` has the signature of ``Client.call``, so ``Scene`` takes either.

The program answers in order, one line per request, so there is no reader thread: a call writes its line and reads
the next. Its stderr is drained into a short tail that explains a death; the parent's death closes its stdin and
the program ends by itself. A scene left open is closed when the interpreter exits, before its threads are frozen.
"""
import atexit
import collections
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
import threading
import weakref

from .client import check

KE_CORE = "KE_CORE"
EXE = "kinetica-core" + (".exe" if os.name == "nt" else "")


def find_core(executable=None):
    """The program's path: the argument, KE_CORE, beside the package (a bundle), build/ of the source tree, PATH."""
    given = executable or os.environ.get(KE_CORE)
    if given:
        if not (os.path.isfile(given) and os.access(given, os.X_OK)):
            raise FileNotFoundError(f"kinetica-core: no such executable file {given!r}" + (f" (from {KE_CORE})" if not executable else ""))
        return given
    here = os.path.dirname(os.path.abspath(__file__))
    beside = os.path.dirname(os.path.dirname(os.path.dirname(here)))  # <root>/clients/python/kinetica: the sources or the program's folder
    places = [os.path.join(beside, EXE), os.path.join(beside, "build", EXE), os.path.join(beside, "build", "Release", EXE),
              os.path.join(os.path.dirname(beside), "MacOS", EXE)]  # a macOS bundle: the package in Resources, the program in MacOS
    found = next((p for p in places if os.path.isfile(p)), None) or shutil.which(EXE)
    if not found:
        raise FileNotFoundError("kinetica-core is not built: run `cmake --build build --target kinetica-core`, or set "
                                f"{KE_CORE}=/path/to/{EXE} (looked in: {', '.join(places)}, PATH)")
    return found


def _drain(stream, tail):
    for line in stream:
        tail.append(line.decode("utf-8", "replace").rstrip())


# The scenes not closed yet: closed at exit while the drain threads still run. Closed later - by the collector, once
# the interpreter has frozen its daemon threads - the stderr a frozen drain holds could not be closed: Python aborted.
_open = weakref.WeakSet()
atexit.register(lambda: [core.close() for core in list(_open)])


class Core:
    def __init__(self, executable=None):
        binary = Path(find_core(executable)).resolve()
        self._proc = subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.PIPE, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        self._tail = collections.deque(maxlen=20)
        self._lock = threading.Lock()
        self._graph = None
        # Keep the inference backend identical to the editor when its sibling library was built.
        library = binary.with_name("kinetica_c.dll" if os.name == "nt" else
                                   "libkinetica_c.dylib" if sys.platform == "darwin" else "libkinetica_c.so")
        self._library_path = str(library) if library.is_file() else None
        self._next = 0
        self._owed = 0
        self._closed = False
        self._drainer = threading.Thread(target=_drain, args=(self._proc.stderr, self._tail), name="kinetica-core-stderr", daemon=True)
        self._drainer.start()
        _open.add(self)

    def _gone(self):
        code = self._proc.wait()
        return ConnectionError(f"kinetica-core exited (code {code})" + "".join(f": {t}" for t in self._tail))

    def call(self, op, /, py=None, **args):  # op positional: an operation may have a field named op (console_type)
        """The answer of one operation (raises OperationError when it failed); `py` is the window console's line: not sent."""
        with self._lock:
            if self._closed:
                raise ConnectionError("kinetica-core was closed")
            while self._owed:
                self._read()
                self._owed -= 1
            self._next += 1
            request = {"id": self._next, "op": op, "args": args}
            if self._graph and op in ("sim_step", "graph_get"):
                request["graph_callbacks"] = True
            line = json.dumps(request, ensure_ascii=False) + "\n"
            try:
                self._proc.stdin.write(line.encode("utf-8"))
                self._proc.stdin.flush()
            except OSError:
                raise self._gone() from None
            self._owed = 1
            envelope = self._read()
            while "node" in envelope and request.get("graph_callbacks") and op == "sim_step":
                data = self._graph.evaluate(envelope["node"], envelope["inputs"], envelope["ns"])
                self._proc.stdin.write(data + b"\n")
                self._proc.stdin.flush()
                envelope = self._read()
            self._owed = 0
            # a line the program could not parse is answered without an id: it is this request's answer
            if envelope.get("id", self._next) != self._next:
                raise ConnectionError("kinetica-core answered out of order")
            answer = check(op, envelope.get("result", {}))
            if self._graph:
                self._graph = self._graph.after(op, args, answer)
            return answer

    def _read(self):
        reply = self._proc.stdout.readline()
        if not reply:
            raise self._gone()
        return json.loads(reply)

    def __del__(self):
        if hasattr(self, "_drainer"):
            self.close()

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._graph = None
            try:
                self._proc.stdin.close()
            except OSError:
                pass  # the child is gone; the rest of close still reaps it
            try:
                self._proc.wait(5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
            self._drainer.join()
            self._proc.stdout.close()
            self._proc.stderr.close()
