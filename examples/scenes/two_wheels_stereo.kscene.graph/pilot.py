"""Drive the two-wheel robot with a stereo-trained MLP, exposing the actual activations."""
import hashlib
import json
from math import atan2, exp, isfinite, remainder, tanh, tau
from pathlib import Path
from random import Random
from typing import NamedTuple

Angle = float
BodyQuaternion = tuple
KINETICA_LAYERS = (4, 12, 8, 2)
KINETICA_WEIGHT_TEST = True


def load_layers(mode):
    if mode == "trained":
        return json.loads(Path(__file__).with_name("pilot.json").read_text(encoding="utf-8"))["layers"]
    if mode not in ("zero", "random"):
        raise ValueError(mode)
    rng = Random(42)
    layers = []
    for n, m in zip(KINETICA_LAYERS, KINETICA_LAYERS[1:]):
        scale = n**-.5 if mode == "random" else 0.
        layers.append(([[rng.uniform(-scale, scale) for _ in range(n)] for _ in range(m)], [0.]*m))
    return layers


layers = load_layers(globals().get("KINETICA_WEIGHT_MODE", "trained"))
if len(layers) != len(KINETICA_LAYERS)-1 or any(
        len(b) != m or len(w) != m or any(len(row) != n for row in w)
        or not all(isfinite(x) for row in [*w, b] for x in row)
        for (w, b), n, m in zip(layers, KINETICA_LAYERS, KINETICA_LAYERS[1:])):
    raise ValueError("Invalid stereo pilot weights")
KINETICA_WEIGHTS = [w for w, _ in layers]
KINETICA_WEIGHT_ID = hashlib.sha256(json.dumps(layers).encode()).hexdigest()


class Stick(NamedTuple):
    throttle: float
    turn: float


previous = None
rate = 0.
aim_filtered = 0.


def compute(aim: Angle, quality: float, age_s: float, attitude: BodyQuaternion, speed_mps: float,
            *, dt: float) -> Stick:
    global previous, rate, aim_filtered, kinetica_frame
    if (not 0 < dt < .1 or not all(map(isfinite, (aim, quality, age_s, *attitude, speed_mps)))
            or quality < .35 or not 0 <= age_s <= .30):
        previous = None
        rate = aim_filtered = 0.
        kinetica_frame = None
        return Stick(0., 0.)
    w, x, y, z = attitude
    yaw = atan2(2*(x*z-w*y), 1-2*(y*y+z*z))
    if previous is None:
        aim_filtered = aim
    else:
        rate += (1-exp(-dt/.08))*(remainder(yaw-previous, tau)/dt-rate)
        aim_filtered += (1-exp(-dt/.085))*(aim-aim_filtered)
    previous = yaw
    # Hidden layers use tanh. The two linear outputs are saturated like joystick axes.
    values = [[aim_filtered, rate/1.5, age_s/.30, speed_mps]]
    for index, (matrix, bias) in enumerate(layers):
        z = [b+sum(w*x for w, x in zip(row, values[-1])) for row, b in zip(matrix, bias)]
        values.append([tanh(v) for v in z] if index < len(layers)-1 else [max(-1., min(1., v)) for v in z])
    stick = Stick(*values[-1])
    kinetica_frame = dict(layers=values,
                          inputs=["Угол прохода, рад", "Поворот / 1,5 рад/с", "Возраст / 0,30 с", "Скорость, м/с"],
                          outputs=["Ход", "Поворот"],
                          label=f"Ход {stick.throttle:+.2f}   Поворот {stick.turn:+.2f}   Кадр {age_s*1000:.0f} мс")
    return stick
