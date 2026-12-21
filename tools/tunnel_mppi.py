"""Local MPPI teacher for the tunnel referee. No map, warm start or persistent RNG."""

from math import cos, exp, fsum, isfinite, sin
from random import Random

STEP = 0.1
HORIZON = 10
TEMPERATURE = 0.09
CRUISE = 1.28
TURN_RATE = 1.08


def proposals(seed=173, groups=8):
    """Fixed, correlated perturbations with both steering and speed reflections."""
    rng = Random(seed)
    yield ((0.0, 0.0),) * HORIZON
    for _ in range(groups):
        dv, dw = rng.gauss(0.0, 0.12), rng.gauss(0.0, 0.22)
        sequence = []
        for _ in range(HORIZON):
            sequence.append((dv, dw))
            dv = 0.83 * dv + rng.gauss(0.0, 0.065)
            dw = 0.83 * dw + rng.gauss(0.0, 0.12)
        for sign_v in (-1, 1):
            for sign_w in (-1, 1):
                yield tuple((sign_v * v, sign_w * w) for v, w in sequence)


BANK = tuple(proposals())


def clip(x, limit=1.0):
    return min(limit, max(-limit, x))


def tunnel_command(d, a, k, speed, yaw_rate):
    """Predict the axle in lane coordinates. Positive d and a require left steering."""
    if not all(map(isfinite, (d, a, k, speed, yaw_rate))):
        return 0.0, 0.0
    target = max(0.50, 1.12 - 0.32 * abs(k) - 0.60 * abs(a) - 0.68 * abs(d))
    turn = clip((speed * k - 3.3 * a - 3.2 * d) / TURN_RATE)
    feed = clip(target * k / TURN_RATE)
    nominal = [feed + (turn - feed) * 0.78**i for i in range(HORIZON)]
    candidates = []
    for sequence in BANK:
        y, angle, v, w = d, a, speed, yaw_rate
        err = cost = 0.0
        for i, (dv, dw) in enumerate(sequence):
            throttle = max(0.0, min(1.0, target / CRUISE + dv))
            steer = clip(nominal[i] + dw)
            if i == 0:
                first = (throttle, steer)
            # Reduced model of drive.py and steering.py, not the Box3D referee.
            v += clip((CRUISE * throttle - v) * STEP / (STEP + 0.46), 1.02 * STEP)
            request = TURN_RATE * steer
            stick = clip(steer + 0.2 * (request + 2 * err - w))
            rate = stick * (0.32 + 1.30 * abs(stick))
            w += clip((rate - w) * STEP / (STEP + 0.20), 6.6 * STEP)
            err = clip(err + STEP * (request - w), 0.18)
            ds = STEP * v * cos(angle) / max(0.5, 1.0 - k * y)
            y += STEP * v * sin(angle)
            angle += STEP * w - k * ds
            # Soft margin for the narrowest lane, separate from measured contacts.
            excess = max(0.0, abs(y) - 0.12)
            cost += STEP * (
                24 * y * y
                + 1.4 * angle * angle
                + 80 * excess * excess
                + 2.5 * (v - target) ** 2
                + 0.32 * dw * dw
                + 0.55 * dv * dv
            )
        candidates.append((cost, *first))
    best = min(candidates)[0]
    weights = [exp((best - cost) / TEMPERATURE) for cost, _, _ in candidates]
    total = fsum(weights)
    return tuple(clip(fsum(w * row[j] for w, row in zip(weights, candidates)) / total) for j in (1, 2))
