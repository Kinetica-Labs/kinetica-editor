"""Compose graph documents in Python. The editor or core checks the port types."""
from copy import deepcopy


class Graph:
    """Override build() and call super().build() to extend an existing assembly."""

    def __init__(self):
        self._ids = {}
        self._used_ids = set()
        self._steps = []
        self._connected = set()
        self.build()

    def build(self):
        """Declare nodes and connections in their presentation order."""

    def node(self, key, kind, name, *, id, x, y, **settings):
        """Give a node a local key and a stable document id."""
        if not key.isidentifier() or key in self._ids:
            raise ValueError(f"Invalid or duplicate node key: {key!r}")
        if type(id) is not int or id <= 0 or id in self._used_ids:
            raise ValueError(f"Invalid or duplicate node id: {id}")
        if "type" in settings:
            raise ValueError("Use kind to set the node type")
        self._ids[key] = id
        self._used_ids.add(id)
        self._steps.append(("node", dict(id=id, type=kind, name=name, x=x, y=y, **deepcopy(settings))))

    def _endpoint(self, address):
        key, _, port = address.partition(".")
        if key not in self._ids or not port or "." in port:
            raise ValueError(f"Expected a declared node and port: {address!r}")
        return self._ids[key], port

    def connect(self, source, target):
        """Wire two named ports, e.g. imu.gyro to fusion.gyro."""
        start, output = self._endpoint(source)
        end, input_port = self._endpoint(target)
        if target in self._connected:
            raise ValueError(f"Input already connected: {target}")
        self._connected.add(target)
        self._steps.append(("wire", {"from": start, "out": output, "to": end, "in": input_port}))

    def steps(self):
        """Yield independent node/wire declarations in construction order."""
        yield from deepcopy(self._steps)

    def document(self):
        """Return a detached document for graph_compile."""
        doc = {"nodes": [], "wires": []}
        for kind, item in self.steps():
            doc[kind + "s"].append(item)
        return doc

    def compile(self, editor, *, apply=False, revision=None):
        """Check the complete assembly, optionally applying it as one editor change."""
        return editor.graph_compile(document=self.document(), apply=apply, revision=revision)
