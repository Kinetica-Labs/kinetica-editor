"""Typed Python graph functions. Inspecting a signature never runs scene code."""
import ast
import contextlib
import json
import math
from pathlib import Path
import sys

CHANNELS = {"float": "value", "Angle": "angle", "AngularSpeed": "angularSpeed",
            "Count": "count", "Quaternion": "orientation", "Accel": "accel",
            "Gyro": "gyro", "Velocity": "velocity", "Position": "position", "BodyQuaternion": "bodyOrientation",
            "LidarScan": "scan", "StereoCamera": "camera"}


def assembly(source):
    """Read one declarative editor call. Never evaluate the call or any embedded expression."""
    call = ast.parse(source.strip(), mode="eval").body
    if not (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
            and isinstance(call.func.value, ast.Name) and call.func.value.id == "ed"
            and call.func.attr == "graph_compile" and not call.args):
        raise ValueError("Expected ed.graph_compile(document={...}, apply=True)")
    fields = {kw.arg: kw.value for kw in call.keywords}
    if (len(fields) != len(call.keywords) or set(fields) != {"document", "apply"}
            or not isinstance(fields["apply"], ast.Constant) or fields["apply"].value is not True
            or not isinstance(fields["document"], ast.Dict)):
        raise ValueError("Expected document={...}, apply=True")

    def read(node):
        if isinstance(node, ast.Dict):
            result = {}
            for key, value in zip(node.keys, node.values):
                if not isinstance(key, ast.Constant) or not isinstance(key.value, str) or key.value in result:
                    raise ValueError(f"Line {node.lineno}: expected unique string keys")
                result[key.value] = read(value)
            return result
        if isinstance(node, ast.List):
            return [read(v) for v in node.elts]
        if isinstance(node, ast.Constant) and type(node.value) in (str, bool):
            return node.value
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.UAdd)):
            sign, number = (-1 if isinstance(node.op, ast.USub) else 1), node.operand
        else:
            sign, number = 1, node
        if isinstance(number, ast.Constant) and type(number.value) in (int, float) and math.isfinite(number.value):
            return sign * number.value
        raise ValueError(f"Line {node.lineno}: expected a literal")

    return {"document": read(fields["document"])}


def signature(source):
    tree = ast.parse(source)
    definitions = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "compute"]
    if len(definitions) != 1:
        raise ValueError("Define one function: def compute(left: Angle, right: Angle) -> Angle")
    fn = definitions[0]
    args = fn.args
    if args.kwonlyargs and ([arg.arg for arg in args.kwonlyargs] != ["dt"]
                            or not isinstance(args.kwonlyargs[0].annotation, ast.Name)
                            or args.kwonlyargs[0].annotation.id != "float"):
        raise ValueError("The only keyword-only parameter is dt: float (simulation seconds)")
    if (args.vararg or args.kwarg or args.posonlyargs or args.defaults
            or fn.decorator_list or len(args.args) > 16):
        raise ValueError("Use up to 16 typed positional parameters without defaults or decorators")

    roles = {}

    def channel(annotation, port=None):
        role = None
        if (isinstance(annotation, ast.Subscript) and isinstance(annotation.value, ast.Name)
                and annotation.value.id == "Annotated"):
            parts = annotation.slice
            if not (isinstance(parts, ast.Tuple) and len(parts.elts) == 2
                    and isinstance(parts.elts[1], ast.Constant) and isinstance(parts.elts[1].value, str)):
                raise ValueError('Expected Annotated[float, "drive.turn"]')
            annotation, label = parts.elts
            role = label.value
            if len(role) > 64 or not role.isascii() or not all(word.isidentifier() for word in role.split(".")):
                raise ValueError("Expected a short role such as drive.turn")
        name = annotation.id if isinstance(annotation, ast.Name) else getattr(annotation, "value", None)
        if name not in CHANNELS:
            raise ValueError("Expected " + ", ".join(CHANNELS))
        if role:
            roles[port or "out." + CHANNELS[name]] = role
        return CHANNELS[name]

    # NamedTuple exposes stable port names without evaluating annotations or running the file.
    spec = {"names": [arg.arg for arg in args.args], "channels": [channel(arg.annotation, "in." + arg.arg) for arg in args.args],
            "line": fn.lineno, "dt": bool(args.kwonlyargs)}
    result = next((n for n in tree.body if isinstance(n, ast.ClassDef)
                   and n.name == getattr(fn.returns, "id", None)
                   and any(isinstance(b, ast.Name) and b.id == "NamedTuple" for b in n.bases)), None)
    if result is None:
        spec["output"] = channel(fn.returns)
        kinds = [spec["output"]]
    else:
        fields = [n for n in result.body if isinstance(n, ast.AnnAssign) and isinstance(n.target, ast.Name)]
        names = [field.target.id for field in fields]
        if not 2 <= len(names) <= 16 or len(names) != len(set(names)):
            raise ValueError("Use 2 to 16 unique NamedTuple fields")
        kinds = [channel(field.annotation, "out." + field.target.id) for field in fields]
        spec.update(outputs=names, returns=kinds)
    if roles:
        spec["roles"] = roles
    if any(kind not in ("value", "angle", "angularSpeed", "position") for kind in kinds):
        raise ValueError("Return float, Angle, AngularSpeed, Position or a NamedTuple of these")
    # A literal declaration makes the diagram available before trusting a script.
    for statement in tree.body:
        if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                and getattr(statement.targets[0], "id", "") == "KINETICA_LAYERS"):
            sizes = ast.literal_eval(statement.value)
            if (not isinstance(sizes, (tuple, list)) or not 2 <= len(sizes) <= 8
                    or not all(type(n) is int and 1 <= n <= 128 for n in sizes)):
                raise ValueError("KINETICA_LAYERS: expected 2..8 widths of 1..128")
            spec["layers"] = list(sizes)
        if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                and getattr(statement.targets[0], "id", "") == "KINETICA_WEIGHT_TEST"
                and isinstance(statement.value, ast.Constant) and statement.value.value is True):
            spec["weight_test"] = True
        if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                and getattr(statement.targets[0], "id", "") == "KINETICA_PATHS"
                and isinstance(statement.value, ast.Constant) and statement.value.value is True):
            spec["paths"] = True
    return spec


def network_metadata(sizes, env):
    """Send static dense weights once. Bad diagnostics must not stop a controller."""
    result = {}
    identity = env.get("KINETICA_WEIGHT_ID")
    if isinstance(identity, str):
        result["weight_id"] = identity[:64]
    try:
        matrices = env.get("KINETICA_WEIGHTS", [])
        if len(matrices) != len(sizes)-1:
            return result
        weights = []
        for matrix, inputs, outputs in zip(matrices, sizes, sizes[1:]):
            if len(matrix) != outputs or any(len(row) != inputs for row in matrix):
                return result
            weights.append([[scalar(w) for w in row] for row in matrix])
        # Reserve space for the rest of the 64 KiB initialization packet.
        if len(json.dumps(weights)) <= 60000:
            result["weights"] = weights
    except Exception:
        pass
    return result


def network_stages(stages):
    """Optional, bounded channel maps before the dense head. Never export buffers."""
    if not isinstance(stages, (tuple, list)) or not 1 <= len(stages) <= 8:
        return []
    result = []
    remaining = 800
    try:
        for name, rows in stages:
            if type(name) is not str or not 1 <= len(name) <= 20 or not 1 <= len(rows) <= 32:
                return []
            width = len(rows[0])
            remaining -= len(rows)*width
            if remaining < 0 or not 1 <= width <= 128 or any(len(row) != width for row in rows):
                return []
            result.append([name, [[round(scalar(x), 5) for x in row] for row in rows]])
    except Exception:
        return []
    return result


def receptive_fields(maps, specs):
    """Consecutive ordinary Conv1d maps, starting at the input, with no dilation."""
    if not isinstance(specs, (tuple, list)) or not 0 < len(specs) < len(maps):
        return []
    result = []
    for i, spec in enumerate(specs):
        if (not isinstance(spec, (tuple, list)) or len(spec) != 3
                or any(type(v) is not int for v in spec)):
            return []
        size, stride, pad = spec
        width = len(maps[i][1][0])
        if not (1 <= stride <= size <= 128 and 0 <= pad < size
                and (width+2*pad-size)//stride+1 == len(maps[i+1][1][0])):
            return []
        result.append(list(spec))
    return result


def network_frame(sizes, frame):
    """A malformed diagnostic must never interrupt the control loop."""
    if not isinstance(frame, dict):
        return None
    try:
        label = frame.get("label", "")
        if type(label) is not str:
            return None
        layers = frame["layers"]
        if len(layers) != len(sizes) or any(len(row) != n for row, n in zip(layers, sizes)):
            return None
        result = {"label": label[:120], "layers": [[scalar(x) for x in row] for row in layers]}
        if "attention" in frame:
            rows = frame["attention"]
            if not 2 <= len(rows) <= 16 or any(len(r) != len(rows) for r in rows):
                return None
            matrix = [[scalar(x) for x in row] for row in rows]
            if any(min(row) < 0 or abs(sum(row)-1.) > 1e-5 for row in matrix):
                return None
            result["attention"] = matrix
        for key, width in (("inputs", sizes[0]), ("outputs", sizes[-1])):
            names = frame.get(key)
            if (isinstance(names, (tuple, list)) and len(names) == width <= 16
                    and all(type(s) is str and len(s) <= 32 for s in names)):
                result[key] = list(names)
        maps = network_stages(frame.get("stages"))
        if maps and len(json.dumps(result)) + len(json.dumps(maps)) < 60000:
            result["stages"] = maps
            kernels = receptive_fields(maps, frame.get("kernels"))
            if kernels:
                result["kernels"] = kernels
        return result
    except Exception:
        return None


def scalar(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Each output must be a finite scalar")
    return float(value)


def output_value(kind, value):
    if kind == "position":
        if not isinstance(value, (tuple, list)) or len(value) != 3:
            raise ValueError("Position requires (x, y, z) in metres")
        return [scalar(axis) for axis in value]
    return scalar(value)


def path_frame(frame):
    """Bound optional diagnostics and keep malformed lines out of the drive protocol."""
    try:
        if not isinstance(frame, dict):
            return None
        result = {}
        for key, limit in (("candidates", 24), ("rejected", 8), ("selected", 1), ("moving", 8)):
            lines = frame.get(key, [])
            if not isinstance(lines, (tuple, list)) or len(lines) > limit:
                return None
            result[key] = []
            for line in lines:
                if not isinstance(line, (tuple, list)) or not 2 <= len(line) <= 24:
                    return None
                points = []
                for x, z in line:
                    x, z = scalar(x), scalar(z)
                    if max(abs(x), abs(z)) > 10000:
                        return None
                    points.append([round(x, 4), round(z, 4)])
                result[key].append(points)
        return result if any(result.values()) else None
    except (TypeError, ValueError, OverflowError):
        return None


class Program:
    """One authorized Code instance. The editor worker and local training SDK use identical timing."""

    def __init__(self, packet):
        env = {"__name__": "node", "__file__": packet["path"], "Angle": float,
               "AngularSpeed": float, "Count": int, "Quaternion": tuple,
               "BodyQuaternion": tuple, "LidarScan": dict, "StereoCamera": dict,
               "Velocity": tuple, "Position": tuple, "Gyro": tuple, "Accel": tuple}
        spec = signature(packet["source"])
        if packet.get("library"):
            env["KINETICA_LIBRARY"] = packet["library"]
        if spec.get("weight_test"):
            mode = packet.get("weight_mode", "trained")
            if mode not in ("trained", "random", "zero"):
                raise ValueError("weight_mode")
            env["KINETICA_WEIGHT_MODE"] = mode
        self.last_ns = None
        exec(compile(packet["source"], packet["path"], "exec"), env)
        compute = env["compute"]
        self.env, self.spec, self.compute = env, spec, compute
        reply = {"ready": True}
        if "layers" in spec:
            reply.update(network_metadata(spec["layers"], env))
        self.ready = reply

    def evaluate(self, packet):
        spec, env, compute = self.spec, self.env, self.compute
        args = [tuple(arg) if isinstance(arg, list) else int(arg) if channel == "count" else arg
                for channel, arg in zip(spec["channels"], packet["inputs"])]
        ns = packet.get("ns", 0)
        # Timestamp on the graph clock, shared with asynchronous sensor observations.
        env["kinetica_time_ns"] = ns
        dt = 0.0 if self.last_ns is None else (ns - self.last_ns) * 1e-9
        self.last_ns = ns
        value = compute(*args, dt=dt) if spec["dt"] else compute(*args)
        if "outputs" in spec:
            if not isinstance(value, tuple) or list(getattr(value, "_fields", ())) != spec["outputs"]:
                raise ValueError("Return the declared NamedTuple")
            reply = {"values": [output_value(kind, v) for kind, v in zip(spec["returns"], value)]}
        else:
            reply = {"value": output_value(spec["output"], value)}
        if spec.get("paths") and "kinetica_paths" in env:
            reply["paths"] = path_frame(env.pop("kinetica_paths"))
        if "layers" in spec and "kinetica_frame" in env:
            frame = network_frame(spec["layers"], env.pop("kinetica_frame"))
            reply["network"] = frame
        return reply


def serve():
    stream = sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
        for line in sys.stdin:
            try:
                packet = json.loads(line)
                if "assembly" in packet:
                    reply = assembly(packet["assembly"])
                elif "inspect" in packet:
                    reply = signature(packet["inspect"])
                elif "source" in packet:
                    program = Program(packet)
                    reply = program.ready
                else:
                    reply = program.evaluate(packet)
            except BaseException as exc:
                reply = {"error": f"{type(exc).__name__}: {exc}"[:500]}
            print(json.dumps(reply, allow_nan=False), file=stream, flush=True)


if __name__ == "__main__":
    # The editor launches Python with -I. Expose only the shipped SDK, never the scene directory.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    serve()
