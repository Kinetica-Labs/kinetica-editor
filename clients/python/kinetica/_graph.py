"""Explicitly trusted Code nodes for local training. All routing and scheduling stay in kecore."""
import json
from pathlib import Path
import re

from .node_worker import Program, signature


class GraphPrograms:
    def __init__(self, file, trust_code, stereo, library):
        if type(trust_code) is not bool:
            raise TypeError("trust_code must be True or False")
        scene = Path(file).absolute()
        self.document = json.loads(Path(str(scene) + ".graph.json").read_text(encoding="utf-8"))
        self.sources = {}
        self.programs = {}
        self.stereo = stereo
        folder = Path(str(scene) + ".graph")
        for node in self.document["nodes"]:
            if node.get("type") != "code" or not trust_code:
                continue
            name = node["file"]
            if not re.fullmatch(r"[A-Za-z_][a-zA-Z_0-9]{0,79}\.py", name):
                raise ValueError(f"Invalid graph filename {name!r}")
            path = folder / name
            if path.is_symlink() or folder.is_symlink():
                raise ValueError(f"Expected local graph code in {folder}")
            source = path.read_text(encoding="utf-8")
            spec = signature(source)
            if (spec["names"] != node["inputs"] or spec["channels"] != node["channels"]
                    or spec.get("outputs", [spec.get("output")]) != node["outputs"]
                    or spec.get("returns", []) != node.get("returns", [])):
                raise ValueError(f"{name}: signature changed, recompile the graph in the editor")
            if "camera" in spec["channels"] and not callable(stereo):
                raise ValueError(f"{name}: this host has no renderer. Supply stereo(sensor, ns) for measured images")
            node["roles"] = spec.get("roles", {})
            self.sources[node["id"]] = {"path": str(path), "source": source, "library": library}

    def after(self, op, args, answer):
        if op in ("scene_new", "scene_open") or (op == "graph_compile" and args.get("apply")):
            return None
        if op == "sim_stop" or answer.get("play_stopped"):
            self.programs.clear()
        return self

    def evaluate(self, node, inputs, ns):
        try:
            if node not in self.programs:
                self.programs[node] = Program(self.sources[node])
            program = self.programs[node]
            for key, value in zip(program.spec["channels"], inputs):
                if key == "camera":
                    value["frame"] = self.stereo(value["sensor"], ns)
            reply = program.evaluate({"inputs": inputs, "ns": ns})
            # Diagnostics are display-only. Do not transfer neural activations over the control pipe.
            data = {k: reply[k] for k in ("value", "values") if k in reply}
            return json.dumps(data, allow_nan=False).encode()
        except BaseException as exc:
            return json.dumps({"error": f"{type(exc).__name__}: {exc}"[:500]}).encode()
