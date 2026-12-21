"""Run the trained depth CNN, six-exposure GRU and two linear stick outputs in NumPy."""
from collections import deque
import hashlib
from math import isfinite
from pathlib import Path
import runpy
from typing import NamedTuple

import cv2
import numpy as np

StereoCamera = dict
Angle = float
KINETICA_LAYERS = (26, 40, 16, 2)
KINETICA_WEIGHT_TEST = True
folder = Path(__file__).resolve().parent
Stream = runpy.run_path(str(folder.parent / "depz_balance_stereo.kscene.graph/stereo.py"))["Stream"]


def load_weights(mode):
    if mode not in ("trained", "random", "zero"):
        raise ValueError(mode)
    shapes = {"cnn.0": (8, 2, 3, 3), "cnn.2": (12, 8, 3, 3), "cnn.4": (8, 12, 3, 3),
              "embed": (24, 256), "head.0": (40, 26), "head.2": (16, 40), "head.4": (2, 16)}
    expected = {}
    for name, shape in shapes.items():
        expected[name+".weight"], expected[name+".bias"] = shape, shape[:1]
    for key, width in (("ih", 24), ("hh", 16)):
        expected[f"memory.weight_{key}_l0"] = (48, width)
        expected[f"memory.bias_{key}_l0"] = (48,)
    rng = np.random.default_rng(42)
    params = {}
    with np.load(folder / "model.npz", allow_pickle=False) as archive:
        if set(archive.files) != set(expected):
            raise ValueError("Unexpected stereo model parameters")
        for name, shape in expected.items():
            value = archive[name]
            if value.shape != shape or value.dtype != np.float32 or not np.isfinite(value).all():
                raise ValueError(name)
            if mode == "zero":
                value = np.zeros_like(value)
            elif mode == "random":
                value = rng.normal(0., .12, shape).astype(np.float32)
            params[name] = value
    return params


p = load_weights(globals().get("KINETICA_WEIGHT_MODE", "trained"))
KINETICA_WEIGHT_ID = hashlib.sha256(b"".join(w.tobytes() for w in p.values())).hexdigest()
KINETICA_WEIGHTS = [p[f"head.{i}.weight"].tolist() for i in (0, 2, 4)]


def pool(disparity, fx, baseline):
    if disparity.shape != (256, 512) or not 0. < fx*baseline < 1000.:
        return None
    valid = ((disparity > 8) & (disparity < 95*16)).astype(np.float32)
    if valid.mean() < .08:
        return None
    depth = 16.*fx*baseline / np.maximum(disparity.astype(np.float32), 1.)
    image = np.stack([np.minimum(1., depth/3.5)*valid, valid], axis=-1)
    return cv2.resize(image, (64, 32), interpolation=cv2.INTER_AREA).transpose(2, 0, 1)


def thumbnail(x):
    return x.reshape(4, x.shape[0]//4, 8, x.shape[1]//8).mean((1, 3)).tolist()


def encode(image):
    """Cross-correlation in CHW order. Keep the spatial layout through flattening."""
    x = image
    stages = [("Z · 64×32", thumbnail(x[0])), ("Маска", thumbnail(x[1]))]
    for i in range(3):
        prefix = f"cnn.{2*i}"
        padded = np.pad(x, ((0, 0), (1, 1), (1, 1)))
        tiles = np.lib.stride_tricks.sliding_window_view(padded, (3, 3), axis=(1, 2))
        x = np.einsum("chwkl,ockl->ohw", tiles[:, ::2, ::2], p[prefix+".weight"])
        x = np.maximum(0., x + p[prefix+".bias"][:, None, None])
        stages.append((f"Conv {i+1} · max {len(x)}", thumbnail(x.max(0))))
    features = np.tanh(p["embed.weight"] @ x.ravel() + p["embed.bias"])
    return features, stages


class Camera(Stream):
    def measure(self, stamp, left, right, disparity, fx, baseline):
        image = pool(disparity, fx, baseline)
        return None if image is None else encode(image)


class Memory:
    def __init__(self):
        self.frames = deque(maxlen=6)
        self.stamp = self.sensor = None
        self.stages = []
        self.hidden = None

    def update(self, sensor, stamp, sample):
        if sensor != self.sensor or (self.stamp is not None and
                                     (stamp < self.stamp or stamp - self.stamp > .40)):
            self.frames.clear()
            self.stamp = None
        if stamp == self.stamp:
            return
        self.sensor, self.stamp = sensor, stamp
        features, stages = sample
        self.frames.append(features)
        # Match torch GRU gate order and the finite training horizon.
        h = np.zeros(16, np.float32)
        states = []
        for x in self.frames:
            a = p["memory.weight_ih_l0"] @ x + p["memory.bias_ih_l0"]
            b = p["memory.weight_hh_l0"] @ h + p["memory.bias_hh_l0"]
            gates = 1./(1. + np.exp(-np.clip(a[:32] + b[:32], -60., 60.)))
            candidate = np.tanh(a[32:] + gates[:16]*b[32:])
            h = candidate + gates[16:]*(h-candidate)
            states.append(h.tolist())
        self.hidden = h
        self.stages = stages + [("Эмбеддинг · 24", np.stack(self.frames).tolist()),
                                 ("GRU · 16", states)]

    def predict(self, state):
        x = np.concatenate((self.hidden, np.asarray(state, np.float32)))
        values = [x.tolist()]
        for i in (0, 2, 4):
            x = p[f"head.{i}.weight"] @ x + p[f"head.{i}.bias"]
            if i != 4:
                x = np.tanh(x)
            values.append(x.tolist())
        return values


class Stick(NamedTuple):
    throttle: float
    turn: float


stream = Camera()
memory = Memory()


def compute(camera: StereoCamera, bearing: Angle, range_m: float, speed_mps: float, pitch: Angle,
            seen: float, to_face_m: float, lateral_m: float, course: Angle, offset_m: float,
            proximity: float, *, dt: float) -> Stick:
    global memory, kinetica_frame
    kinetica_frame = None
    now = kinetica_time_ns * 1e-9
    context = (seen, to_face_m, lateral_m, course, offset_m, proximity)
    if (not 0. < dt <= .1 or not all(map(isfinite, (bearing, range_m, speed_mps, pitch, *context)))
            or range_m <= .02):
        memory = Memory()
        return Stick(0., 0.)
    if "frame" in camera:
        sensor, stamp = camera.get("sensor", 0), camera.get("time", now)
        frame = camera["frame"]
        sample = None if frame is None else stream.measure(None, None, None, *frame)
    else:
        sensor = camera["sensor"]
        result = stream.read(sensor)
        if not result or result[0] != sensor:
            return Stick(0., 0.)
        stamp, sample = result[1], result[-1]
    if sample is None or not 0. <= now - stamp <= .40:
        if now - stamp > .40:
            memory = Memory()
        return Stick(0., 0.)
    memory.update(sensor, stamp, sample)
    state = (max(-1.5, min(1.5, bearing)), min(1.5, range_m),
             max(-.08, min(.52, speed_mps)), max(-.14, min(.14, pitch)), *context)
    values = memory.predict(state)
    stick = Stick(*values[-1])
    kinetica_frame = {
        "layers": values, "stages": memory.stages,
        "inputs": [f"GRU {i+1}" for i in range(16)] + ["Курс, рад", "До точки, м", "Скорость, м/с", "Наклон, рад",
                                                         "Грань", "До грани, м", "Поперёк, м", "Ось, рад", "Сдвиг, м",
                                                         "Близость справа − слева"],
        "outputs": ["Ход", "Поворот"],
        "label": f"GRU {len(memory.frames)}/6   Ход {stick.throttle:+.3f}   Поворот {stick.turn:+.3f}",
    }
    return stick
