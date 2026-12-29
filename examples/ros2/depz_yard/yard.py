"""Surveyed yard in metres. Kinetica X,Z maps to ROS X,-Z."""

import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SCENES = ROOT / "examples/scenes"
SCENE = SCENES / "DEPZ-Terminal.kscene"
OUT = ROOT / "outputs/DEPZ-Yard"

FOLD = 1.403  # thigh pitch in radians, calf pitch is -2 * FOLD
DOG_X, DRONE_X = -0.17, 0.40  # relative to the carrier centre


def stable(fix, target, radius, speed):
    """Require a valid horizontal receiver fix and a low 3D speed."""
    return (
        not fix.get("problem")
        and len(fix.get("position") or ()) == 3
        and len(fix.get("velocity") or ()) == 3
        and math.dist(fix["position"][::2], target[::2]) < radius
        and math.hypot(*fix["velocity"]) < speed
    )


# Source, ID offset, chassis, goal, installed start XZ, docking centre XYZ, cube size, colour.
FLEET = {
    "Husky": (
        "Husky DEPZ — площадка",
        1000,
        32,
        60,
        (-3.35, -2.55),
        (-0.20, 0.53, -2.55),
        1.04,
        (0.12, 0.8, 1),
    ),
    "Go2": (
        "Go2 DEPZ — парк",
        2000,
        2,
        43,
        (-0.37, -2.55),
        (3.4, 0.77, 0.14),
        0.62,
        (1, 0.51, 0.06),
    ),
    "Lumi": (
        "Lumi-Lab",
        3000,
        3,
        30,
        (-1.65, 1.57),
        (1.05, 0.19, 3.13),
        0.38,
        (0.12, 1, 0.6),
    ),
    "E58": (
        "Дрон DEPZ — двор с воротами",
        4000,
        3,
        30,
        (0.20, -2.55),
        (2.35, 1.76, 1.2),
        0.56,
        (1, 0.26, 0.61),
    ),
}
# Centres, footprint XZ and height. Each stack also has a physical collider.
CONTAINERS = [
    (-3.08, -5.58, 6.08, 2.44, 2.59),
    (3.08, -5.58, 6.08, 2.44, 2.59),
    (-6.54, -0.45, 2.44, 6.08, 2.59),
    (6.54, -0.45, 2.44, 6.08, 2.59),
]
CRATES = [
    (0, -0.43, 0.9, 0.9, 0.9),
    (-4.58, 2.08, 0.8, 0.8, 0.8),
    (4.54, -0.58, 0.86, 0.86, 0.86),
    (4.55, 0.33, 0.86, 0.86, 0.86),
    (-4.88, -3.76, 0.54, 0.54, 0.54),
]
