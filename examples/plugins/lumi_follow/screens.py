"""Encode RGB scanlines and atomically refresh the three UV displays in Lumi Lab."""

import atexit
from pathlib import Path
from struct import pack
from tempfile import NamedTemporaryFile
from threading import Lock
from warnings import warn
from zlib import compress, crc32

MODELS = Path(__file__).resolve().parents[2] / "models" / "lumi"
_original = {}
_unavailable = set()
_lock = Lock()


def _chunk(tag, data):
    return pack(">I", len(data)) + tag + data + pack(">I", crc32(tag + data))


def png(width, height, rows):
    header = pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", header) + _chunk(b"IDAT", compress(rows, 1)) + _chunk(b"IEND", b"")


def present(name, data=None):
    """The viewport watches file timestamps. On Stop restore the original PNG byte for byte."""
    path = MODELS / name
    with _lock:
        restore = data is None
        if restore:
            data = _original.get(path)
            if data is None:
                return
        elif path in _unavailable:
            return
        try:
            if path not in _original:
                _original[path] = path.read_bytes()
            tmp = None
            try:
                with NamedTemporaryFile(dir=path.parent, delete=False) as out:
                    tmp = Path(out.name)
                    out.write(data)
                tmp.replace(path)
            finally:
                if tmp is not None:
                    tmp.unlink(missing_ok=True)
            if restore:
                del _original[path]
        except OSError as exc:
            if path not in _unavailable:
                warn(f"Cannot refresh {path}: {exc}")
                _unavailable.add(path)


@atexit.register
def restore_displays():
    for path in list(_original):
        present(path.name)
