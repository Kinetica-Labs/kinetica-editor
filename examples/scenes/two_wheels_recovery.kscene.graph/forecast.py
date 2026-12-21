"""Passive half-second forecast from causal observations at 60 Hz. No simulator pose input."""
from collections import deque
import json
from math import atan2, cos, exp, hypot, isfinite, sin, tanh
from pathlib import Path
from typing import NamedTuple

Angle = AngularSpeed = float
BodyQuaternion = Position = tuple


class Prediction(NamedTuple):
    ready: float
    forward_m: float
    lateral_m: float
    turn_rad: Angle
    half_forward_m: float
    half_lateral_m: float
    half_turn_rad: Angle


EMPTY = Prediction(0., 0., 0., 0., 0., 0., 0.)
KINETICA_LAYERS = (38, 48, 32, 6)
history = deque(maxlen=31)
model = None


def load():
    raw = json.loads(Path(__file__).with_name("forecast.json").read_bytes())
    if (raw["mode"] != "history" or raw["horizon_frames"] != 30 or raw["dt"] != 1/60
            or not 0 < raw["multiplier"] < 100 or raw["scale"] != [.2, .06, .8]):
        raise ValueError("Expected the 60 Hz motion model")
    layers = raw["parameters"]
    sizes = KINETICA_LAYERS
    if len(layers) != len(sizes)-1:
        raise ValueError("Wrong layer count")
    for (w, b), n, m in zip(layers, sizes, sizes[1:]):
        if (len(w) != m or len(b) != m or not all(map(isfinite, b))
                or any(len(row) != n or not all(map(isfinite, row)) for row in w)):
            raise ValueError("Invalid motion weights")
    return raw


def features(samples, dx, dz):
    values = []
    for i in range(6, 31, 6):
        yaw, phase, pitch, rate, speed, v, w = samples[i]
        a = yaw-samples[i-6][0]
        values.extend((pitch*12, rate*4, speed*2.5, 5*atan2(sin(a), cos(a)),
                       -7.5*(phase-samples[i-6][1]), v*2.5, w/2))
    r = hypot(dx, dz)
    s, c = sin(yaw), cos(yaw)
    values.extend(((dx*c+dz*s)/max(.65, r), (dz*c-dx*s)/max(.65, r), min(r/.65, 1.)))
    return values


def predict(values, network):
    global kinetica_frame
    layers = [values]
    for i, (w, b) in enumerate(network["parameters"]):
        values = [a+sum(x*y for x, y in zip(row, values)) for row, a in zip(w, b)]
        if i < 2:
            values = [tanh(v) for v in values]
        layers.append(values)
    kinetica_frame = dict(layers=layers, label="Прогноз на 0,5 с · до пересчёта в метры и радианы",
                          outputs=["Ход", "Снос", "Поворот", "Разброс хода", "Разброс сноса", "Разброс поворота"])
    mean = [v*k for v, k in zip(values, network["scale"])]
    half = [exp(max(-5., min(2., v)))*k*network["multiplier"]
            for v, k in zip(values[3:], network["scale"])]
    return Prediction(1., *mean, *half)


def compute(attitude: BodyQuaternion, goal: Position, pitch: Angle, pitch_rate: AngularSpeed,
            speed_mps: float, wheel: Angle, pos_x: float, pos_z: float, linear_mps: float,
            yaw_rate: AngularSpeed, *, dt: float) -> Prediction:
    global model, kinetica_frame
    if (not isfinite(dt) or abs(dt-1/60) > 1e-5 or
            not all(map(isfinite, (*attitude, *goal, pitch, pitch_rate, speed_mps, wheel,
                                   pos_x, pos_z, linear_mps, yaw_rate)))):
        history.clear()
        kinetica_frame = None
        return EMPTY
    w, x, y, z = attitude
    yaw = atan2(2*(x*z-w*y), 1-2*(y*y+z*z))
    history.append((yaw, pitch+wheel, pitch, pitch_rate, speed_mps, linear_mps, yaw_rate))
    if len(history) < 31:
        return EMPTY
    if model is None:
        model = load()
    return predict(features(history, goal[0]-pos_x, goal[2]-pos_z), model)
