"""Produce a stepped transfer dock and infer its traversable corridor from authored bounds."""

import itertools
import math
import random

# Blend into a lower stance with more velocity feedback before the front
# feet reach the first riser. Keep it through braking on the upper landing.
CLIMB = {
    "x0": -0.015,
    "k_rr": 0.008,
    "i_max": 0.14,
    "k_vi": 1.9,
    "lift": 0.052,
    "height": 0.245,
}


# The loaded detour approaches the dock at a small yaw. Use shorter strides
# and lift the feet higher to clear the risers without changing friction.
DETOUR_CLIMB = dict(CLIMB, speed=0.34, lift=0.070)


def climb_profile(dock, x, flat, *, detour=False):
    """Blend over one stride, using the longitudinal RTK fix in metres."""
    start = round(dock["lower_end"] - 0.55, 2)
    weight = max(0.0, min(1.0, (x - start) / 0.31))
    target = DETOUR_CLIMB if detour else CLIMB
    return {k: flat[k] + (v - flat[k]) * weight for k, v in target.items()}


def make_steps(seed, edge, z, end, base):
    """Adjacent solid treads, one landing at either end. Units are metres."""
    rng = random.Random(seed)
    n = rng.randint(3, 5)
    tread = rng.uniform(0.32, 0.40)
    rise = rng.uniform(0.013, 0.017)
    first = edge + rng.uniform(0.92, 1.06)
    if first + n * tread > end - 0.65:
        raise ValueError("No room for the upper landing")
    cuts = [edge] + [first + i * tread for i in range(n)] + [end]
    for i, (a, b) in enumerate(itertools.pairwise(cuts)):
        yield (a, b, base + i * rise, z)


def geometry(rows):
    """Recognize contiguous ascending, axis-aligned surfaces facing +X."""
    rows = sorted(rows, key=lambda r: r["min"][0])
    if len(rows) < 3:
        raise ValueError("Too few surfaces to identify stairs")
    left = max(r["min"][2] for r in rows)
    right = min(r["max"][2] for r in rows)
    if right - left < 0.70:
        raise ValueError("No common walking corridor")
    rises = []
    for a, b in itertools.pairwise(rows):
        rise = b["max"][1] - a["max"][1]
        if not (
            0.012 <= rise <= 0.018
            and abs(b["min"][0] - a["max"][0]) < 0.002
            and b["size"][0] >= 0.29
        ):
            raise ValueError("Unsupported step height, tread or gap")
        rises.append(rise)
    return {
        "edge": rows[0]["min"][0],
        "height": rows[0]["max"][1],
        "z": (left + right) / 2,
        "lower_end": rows[0]["max"][0],
        "upper_start": rows[-1]["min"][0],
        "end": rows[-1]["max"][0],
        "top": rows[-1]["max"][1],
        "left": left,
        "right": right,
        "count": len(rises),
        "rise": max(rises),
    }


def inspect_dock(ed):
    selected = [o["id"] for o in ed.scene_list(tag="walk_surface")["objects"]]
    if not selected:
        return None
    dock = geometry(ed.scene_bounds(ids=selected)["objects"])
    deck, chassis = (ed.scene_bounds(ids=[i])["bounds"] for i in (1080, 1032))
    if not math.isclose(deck["max"][1], dock["height"], abs_tol=0.025):
        raise ValueError("Deck and lower landing are not level")
    dock["park"] = dock["edge"] - (deck["max"][0] - chassis["center"][0]) + 0.02
    return dock
