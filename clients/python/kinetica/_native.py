"""Optional in-process transport for Scene. The ABI and memory ownership live in src/api/kinetica.h."""
import ctypes as ct
import json
import os
import threading
import weakref

from .client import check

_GraphCallback = ct.CFUNCTYPE(ct.c_size_t, ct.c_void_p, ct.c_int, ct.c_int64, ct.c_char_p, ct.c_void_p, ct.c_size_t)


def _callback(graph):
    @_GraphCallback
    def evaluate(user, node, ns, inputs, out, capacity):
        try:
            data = graph.evaluate(node, json.loads(inputs), ns)
            if len(data) > capacity:
                return 0
            ct.memmove(out, data, len(data))
            return len(data)
        except BaseException:
            return 0
    return evaluate


def _library(path):
    lib = ct.CDLL(os.path.abspath(path))
    ptr, text = ct.c_void_p, ct.c_char_p
    for fn, args, result in ((lib.ke_open, [text], ptr),
                             (lib.ke_call, [ptr, text, text], ptr),
                             (lib.ke_error, [ptr], text),
                             (lib.ke_free, [ptr], None),
                             (lib.ke_close, [ptr], None)):
        fn.argtypes, fn.restype = args, result
    return lib


def _utf8(value):
    if "\0" in value:
        raise ValueError("NUL in C string")
    return value.encode("utf-8")


class NativeCore:
    def __init__(self, library, data_dir):
        self._lock = threading.Lock()
        self._lib = _library(library)
        self._library_path = self._lib._name
        self._graph = None
        if hasattr(self._lib, "ke_set_graph_callback"):
            self._lib.ke_set_graph_callback.argtypes = [ct.c_void_p, _GraphCallback, ct.c_void_p]
            self._lib.ke_set_graph_callback.restype = None
        self._handle = self._lib.ke_open(_utf8(os.fsdecode(data_dir)))
        if not self._handle:
            raise RuntimeError(self._lib.ke_error(None).decode("utf-8", "replace"))
        self._release = weakref.finalize(self, self._lib.ke_close, self._handle)

    def call(self, op, /, py=None, **args):
        payload = json.dumps(args, ensure_ascii=False).encode("utf-8")
        with self._lock:
            if not self._release.alive:
                raise ConnectionError("Native scene was closed")
            # ke_call returns an owned pointer. c_char_p would lose the address needed by ke_free.
            callback = _callback(self._graph) if self._graph and op in ("sim_step", "graph_get") else None
            if callback:
                self._lib.ke_set_graph_callback(self._handle, callback, None)
            try:
                answer = self._lib.ke_call(self._handle, _utf8(op), payload)
            finally:
                if callback:
                    self._lib.ke_set_graph_callback(self._handle, _GraphCallback(), None)
            if not answer:
                raise MemoryError("ke_call returned no answer")
            try:
                raw = ct.string_at(answer)
            finally:
                self._lib.ke_free(answer)
            result = check(op, json.loads(raw))
            if self._graph:
                self._graph = self._graph.after(op, args, result)
            return result

    def close(self):
        with self._lock:
            self._graph = None
            self._release()
