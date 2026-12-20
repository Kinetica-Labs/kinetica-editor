"""Shared dense inference for both the mapped and the lidar-only route."""
import hashlib
import json
from math import cos, degrees, isfinite, sin, tanh
from os import environ
from pathlib import Path
from random import Random
import runpy

drive = runpy.run_path(str(Path(__file__).with_name("drive.py")),
                      init_globals={"CORRIDOR": globals().get("CORRIDOR", False)})


def load_layers(mode):
    if mode == "trained":
        # An evaluation subprocess can compare candidates without touching the live scene.
        path = Path(environ.get("KE_ROUTE_MODEL", Path(__file__).with_name("model_course.json")))
        return json.loads(path.read_text(encoding="utf-8"))["layers"]
    if mode not in ("zero", "random"):
        raise ValueError(mode)
    rng = Random(42)

    def layer(n, m):
        bound = n**-.5 if mode == "random" else 0.
        return ([[rng.uniform(-bound, bound) for _ in range(n)] for _ in range(m)],
                [rng.uniform(-bound, bound) for _ in range(m)])

    return [layer(n, m) for n, m in zip(KINETICA_LAYERS, KINETICA_LAYERS[1:])]


layers = load_layers(globals().get("KINETICA_WEIGHT_MODE", "trained"))
if len(layers) != len(KINETICA_LAYERS)-1 or any(
        len(b) != outputs or len(w) != outputs or any(len(row) != inputs for row in w)
        or not all(isfinite(x) for row in [*w, b] for x in row)
        for (w, b), inputs, outputs in zip(layers, KINETICA_LAYERS, KINETICA_LAYERS[1:])):
    raise ValueError("Invalid route policy dimensions or weights")
KINETICA_WEIGHTS = [w for w, _ in layers]
KINETICA_WEIGHT_ID = hashlib.sha256(json.dumps(layers).encode()).hexdigest()


def infer(d, a, curve, ahead, speed_mps, yaw_rate):
    values = [[d, sin(a), cos(a), curve, ahead, speed_mps/drive["LINEAR"], yaw_rate/drive["RATE_SCALE"]]]
    for matrix, bias in layers:
        values.append([tanh(b+sum(v*x for v, x in zip(row, values[-1])))
                       for row, b in zip(matrix, bias)])
    kinetica_frame = dict(layers=values,
        inputs=["Смещение, м", "sin Δ курса", "cos Δ курса", "Кривизна", "Через 20 см",
                "Отн. скорость", "Отн. вращение"],
        outputs=["Ход", "Поворот"],
        label=f"Смещение {100*d:+.1f} см   Курс {degrees(a):+.1f}°")
    return values[-1], kinetica_frame
