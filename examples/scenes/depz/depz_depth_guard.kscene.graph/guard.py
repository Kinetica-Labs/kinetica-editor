"""Gate the pilot's two commands together. A neutral stick leaves LQR in control."""
from math import isfinite
from typing import Annotated, NamedTuple


class Command(NamedTuple):
    throttle: Annotated[float, "drive.throttle"]
    turn: Annotated[float, "drive.turn"]
    no_frame: float
    stale: float
    poor_depth: float
    blocked: float


def compute(forward: Annotated[float, "intent.forward"], steer: Annotated[float, "intent.steer"],
            age_ms: Annotated[float, "depth.age_ms"], valid_pct: Annotated[float, "depth.valid_pct"],
            ahead_mm: Annotated[float, "depth.ahead_mm"]) -> Command:
    if age_ms < 0 or not all(map(isfinite, (forward, steer, age_ms, valid_pct, ahead_mm))):
        return Command(0., 0., 1., 0., 0., 0.)
    if age_ms > 300:
        return Command(0., 0., 0., 1., 0., 0.)
    if not 35 <= valid_pct <= 100 or ahead_mm < 0:
        return Command(0., 0., 0., 0., 1., 0.)
    if ahead_mm <= 450:
        return Command(0., 0., 0., 0., 0., 1.)
    # A bend brings the side wall into the centre. Keep yaw authority while slowing.
    scale = min(1., (ahead_mm - 450) / 450.)
    return Command(scale * max(0., min(.9375, forward)), max(-1., min(1., steer)),
                   0., 0., 0., 0.)
