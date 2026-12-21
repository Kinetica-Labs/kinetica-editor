"""Drive the balance node with the trained route policy and an external speed envelope."""
import runpy
from math import isfinite
from pathlib import Path
from typing import NamedTuple

Angle = AngularSpeed = float
KINETICA_LAYERS = (7, 24, 16, 2)
KINETICA_WEIGHT_TEST = True
policy = runpy.run_path(str(Path(__file__).with_name("policy.py")), init_globals={
    "CORRIDOR": True,
    "KINETICA_LAYERS": KINETICA_LAYERS,
    "KINETICA_WEIGHT_MODE": globals().get("KINETICA_WEIGHT_MODE", "trained"),
})
KINETICA_WEIGHTS = policy["KINETICA_WEIGHTS"]
KINETICA_WEIGHT_ID = policy["KINETICA_WEIGHT_ID"]
last_frame = None


class Stick(NamedTuple):
    throttle: float
    turn: float


def compute(offset: float, heading: Angle, curve: float, ahead: float, speed_mps: float,
            yaw_rate: AngularSpeed, limit_mps: float, enabled: float, *, dt: float) -> Stick:
    global kinetica_frame, last_frame
    sample = (offset, heading, curve, ahead, speed_mps, yaw_rate)
    if not 0 < dt <= .1 or not all(map(isfinite, (*sample, limit_mps))):
        last_frame = kinetica_frame = None
        return Stick(0., 0.)
    if enabled != 1. or limit_mps < 0:
        # The worker consumes the diagnostic frame on every tick.
        kinetica_frame = (dict(last_frame, label="Стоп · последний расчёт · "+last_frame["label"])
                          if last_frame is not None else None)
        return Stick(0., 0.)
    axes, kinetica_frame = policy["infer"](*sample)
    speed = min(.70, limit_mps)*max(0., axes[0])
    kinetica_frame["label"] += f"   Задано {speed:.2f} м/с   Поворот {axes[1]:+.2f}"
    last_frame = kinetica_frame
    return Stick(speed/policy["drive"]["LINEAR"], axes[1])
