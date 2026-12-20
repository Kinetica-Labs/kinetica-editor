"""Propose a joystick setting and report evidence from the very same depth sample."""
import hashlib
import math
import os
import runpy
from pathlib import Path
from typing import Annotated, NamedTuple

import numpy as np

StereoCamera = dict
KINETICA_LAYERS = (64, 24, 8, 2)
KINETICA_WEIGHT_TEST = True
MAX_STICK = 1.2 / 1.28  # Match the trained straight-line limit in m/s
vision = runpy.run_path(str(Path(__file__).with_name("vision.py")))


def load_weights(mode):
    if mode not in ("trained", "zero", "random"):
        raise ValueError(mode)
    rng = np.random.default_rng(42)
    shapes = [(8, 2, 4, 4), (12, 8, 4, 4), (2, 12, 4, 4), (24, 64), (8, 24), (2, 8)]
    layers = []
    with np.load(Path(__file__).with_name("model.npz")) as data:
        for i, shape in enumerate(shapes):
            w, b = data[f"w{i}"], data[f"b{i}"]
            if (w.shape != shape or b.shape != shape[:1] or not np.isfinite(w).all()
                    or not np.isfinite(b).all()):
                raise ValueError(f"Invalid weights for layer {i}")
            if mode != "trained":
                scale = np.prod(shape[1:])**-.5 if mode == "random" else 0.
                w = rng.uniform(-scale, scale, shape).astype(np.float32)
                b = np.zeros_like(b)
            layers.append((w, b))
    return layers


layers = load_weights(globals().get("KINETICA_WEIGHT_MODE", "trained"))
pilot = None
if globals().get("KINETICA_LIBRARY") and os.environ.get("KE_SPRINT_PYTHON") != "1":
    from kinetica._sprint import StereoPilot
    pilot = StereoPilot(KINETICA_LIBRARY, layers)
KINETICA_WEIGHTS = [w.tolist() for w, _ in layers[3:]]
KINETICA_WEIGHT_ID = hashlib.sha256(b"".join(a.tobytes() for pair in layers for a in pair)).hexdigest()


def thumbnail(image):
    return image.reshape(8, image.shape[0]//8, 16, image.shape[1]//16).mean((1, 3)).tolist()


def encode(image):
    """Cross-correlate with stride 2 and one pixel of padding, as in torch Conv2d."""
    stages = [("Z · 512×256", thumbnail(image[0])), ("Маска", thumbnail(image[1]))]
    if pilot is not None:
        first, second, features, hidden, code, stick = pilot.forward(image)
        for i, maps in enumerate((first, second)):
            stages.append((f"Conv {i+1} · max {len(maps)}", thumbnail(maps.max(0))))
        stages.append(("Conv 3 · 2×4×8", features.reshape(8, 8).tolist()))
        return [v.tolist() for v in (features, hidden, code, stick)], stages
    x = image
    for i, (w, b) in enumerate(layers[:3]):
        padded = np.pad(x, ((0, 0), (1, 1), (1, 1)))
        tiles = np.lib.stride_tricks.sliding_window_view(padded, (4, 4), axis=(1, 2))
        x = np.einsum("chwkl,ockl->ohw", tiles[:, ::2, ::2], w) + b[:, None, None]
        if i < 2:
            x = np.maximum(x, 0.)
            stages.append((f"Conv {i+1} · max {len(x)}", thumbnail(x.max(0))))
        else:
            x = np.tanh(x)
            stages.append(("Conv 3 · 2×4×8", x.reshape(8, 8).tolist()))
    x = x.reshape(64)
    values = [x.tolist()]
    for i, (w, b) in enumerate(layers[3:]):
        x = w @ x + b
        x = np.tanh(x) if i < 2 else np.clip(x, [-MAX_STICK, -1.], [MAX_STICK, 1.])
        values.append(x.tolist())
    return values, stages


class Proposal(NamedTuple):
    forward: Annotated[float, "intent.forward"]
    steer: Annotated[float, "intent.steer"]
    age_ms: Annotated[float, "depth.age_ms"]
    valid_pct: Annotated[float, "depth.valid_pct"]
    ahead_mm: Annotated[float, "depth.ahead_mm"]


def inspect_depth(image):
    # Pool stores mean(Z * valid) / FAR_M. Divide by support before measuring
    # the central patch, otherwise holes would pull obstacles towards the robot.
    depth, support = image[:, 12:20, 28:36]
    good = support >= .5
    ahead = -1
    if good.sum() >= 24:
        distances = vision["FAR_M"] * depth[good] / support[good]
        ahead = math.floor(1000 * float(np.quantile(distances, .20)))
    return encode(image), math.floor(100 * float(image[1].mean())), ahead


stream = vision["Stream"](__file__, inspect_depth, pilot.pool if pilot is not None else vision["pool"])


def compute(camera: StereoCamera, *, dt: float) -> Proposal:
    global kinetica_frame
    if "frame" in camera:
        # A standalone host supplies measured SGBM disparity (x16), fx in pixels and baseline in metres.
        frame = camera["frame"]
        data = stream.observe(getattr(stream, "pool", vision["pool"])(*frame)) if frame is not None else None
        fresh = (data, 0.) if data is not None else None
    else:
        fresh = stream.read(camera["sensor"], dt)
    if fresh is None or not 0 < dt < .1:
        kinetica_frame = None
        return Proposal(0., 0., -1., 0., -1.)
    ((values, stages), coverage, ahead), age = fresh
    forward, steer = values[-1]
    kinetica_frame = {
        "layers": values, "stages": stages, "outputs": ["Ход", "Поворот"],
        "label": f"Запрос {forward:+.2f} / {steer:+.2f}   Кадр {age*1000:.0f} мс   Глубина {coverage}%",
    }
    return Proposal(forward, steer, math.ceil(age * 1000), coverage, ahead)
