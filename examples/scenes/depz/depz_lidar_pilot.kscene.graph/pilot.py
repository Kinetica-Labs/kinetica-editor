"""Execute the exported lidar CNN, five-scan GRU and two-axis stick with NumPy."""
from collections import deque
import hashlib
from math import isfinite
from pathlib import Path
from typing import NamedTuple

import numpy as np

LidarScan = dict
Angle = float
KINETICA_LAYERS = (16, 24, 16, 2)
KINETICA_WEIGHT_TEST = True


class Stick(NamedTuple):
    throttle: float
    turn: float


def load_weights(mode):
    if mode not in ("zero", "trained", "random"):
        raise ValueError(mode)
    rng = np.random.default_rng(42)
    result = {}
    shapes = {"c1": (8, 2, 5), "c2": (8, 8, 5), "h1": (24, 16),
              "h2": (16, 24), "stick": (2, 16)}
    with np.load(Path(__file__).with_name("model.npz")) as data:
        for layer, shape in shapes.items():
            result[layer+".weight"] = shape
            result[layer+".bias"] = shape[:1]
        for kind, width in (("ih", 128), ("hh", 12)):
            result[f"memory.weight_{kind}_l0"] = (36, width)
            result[f"memory.bias_{kind}_l0"] = (36,)
        for name, shape in result.items():
            a = data[name]
            if a.shape != shape or not np.isfinite(a).all():
                raise ValueError(f"Bad weights: {name}")
            if mode == "zero" or (mode == "random" and len(shape) == 1):
                a = np.zeros_like(a)
            elif mode == "random":
                scale = np.prod(shape[1:])**-.5
                a = rng.uniform(-scale, scale, shape).astype(np.float32)
            result[name] = a
    return result


params = load_weights(globals().get("KINETICA_WEIGHT_MODE", "trained"))
head = ("h1", "h2", "stick")
KINETICA_WEIGHTS = [params[name+".weight"].tolist() for name in head]
KINETICA_WEIGHT_ID = hashlib.sha256(b"".join(a.tobytes() for a in params.values())).hexdigest()


def conv(x, name):
    padded = np.pad(x, ((0, 0), (2, 2)))
    patches = np.lib.stride_tricks.sliding_window_view(padded, 5, axis=1)[:, ::2]
    y = np.einsum("ock,cwk->ow", params[name+".weight"], patches)
    return np.maximum(0., y + params[name+".bias"][:, None])


class Memory:
    def __init__(self):
        self.history = deque(maxlen=5)
        self.stamp = -1
        self.stages = []

    def update(self, scan):
        ranges = np.asarray(scan["ranges"], dtype=np.float32)
        if (ranges.shape != (61,) or scan.get("rays_h", 61) != 61
                or scan.get("fov_h_deg", 180.) != 180.):
            return False
        valid = np.isfinite(ranges) & (ranges >= .15) & (ranges < 12.)
        if not valid.any():
            return False
        rays = np.stack([np.where(valid, np.maximum(0., 1.-ranges/3.), 0.), valid])
        first = conv(rays, "c1")
        second = conv(first, "c2")
        self.history.append(second.ravel())
        # Replay the same finite sequence as during training. One update per scan.
        h = np.zeros(12, dtype=np.float32)
        states = []
        for features in self.history:
            a = params["memory.weight_ih_l0"] @ features + params["memory.bias_ih_l0"]
            b = params["memory.weight_hh_l0"] @ h + params["memory.bias_hh_l0"]
            gates = 1./(1.+np.exp(-a[:24]-b[:24]))
            candidate = np.tanh(a[24:] + gates[:12]*b[24:])
            h = candidate + gates[12:]*(h-candidate)
            states.append(h.tolist())
        self.stages = [("Лидар · 2×61", rays.tolist()), ("Conv 1 · 8×31", first.tolist()),
                       ("Conv 2 · 8×16", second.tolist()), ("GRU · 12", states)]
        self.hidden = h
        self.stamp = scan["sample_ns"]
        return True


memory = Memory()
elapsed = 0.


def compute(scan: LidarScan, bearing: Angle, distance: float, speed_mps: float,
            pitch: Angle, *, dt: float) -> Stick:
    global memory, elapsed, kinetica_frame
    kinetica_frame = None
    if not 0. < dt <= .1 or not all(map(isfinite, (bearing, distance, speed_mps, pitch))):
        memory, elapsed = Memory(), 0.
        return Stick(0., 0.)
    elapsed += dt
    stamp = scan["sample_ns"]
    now = kinetica_time_ns
    if now-memory.stamp > 400_000_000:
        memory = Memory()
    if memory.stamp < stamp <= now and now-stamp <= 400_000_000:
        memory.update(scan)
    # Wait for the stationary IMU bias estimate. Never coast on a frozen scan.
    if elapsed < 1.30 or not memory.history or distance <= 0.:
        return Stick(0., 0.)
    state = np.clip([bearing, distance, speed_mps, pitch*3], -1., 1.).astype(np.float32)
    x = np.concatenate((memory.hidden, state))
    values = [x.tolist()]
    for layer in head:
        x = np.tanh(params[layer+".weight"] @ x + params[layer+".bias"])
        values.append(x.tolist())
    kinetica_frame = {
        "layers": values, "stages": memory.stages, "kernels": [(5, 2, 2), (5, 2, 2)],
        "inputs": [f"GRU {i+1}" for i in range(12)] + ["Курс, рад", "До точки, м", "Скорость, м/с", "Наклон × 3"],
        "outputs": ["Ход", "Поворот"],
        "label": f"Ход {x[0]:+.2f}   Поворот {x[1]:+.2f}   Лидар {(now-memory.stamp)*1e-6:.0f} мс",
    }
    return Stick(*values[-1])
