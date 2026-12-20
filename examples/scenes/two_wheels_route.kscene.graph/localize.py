"""Reuse the calibrated localize node of the two-wheel reference scene."""
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = AngularSpeed = float
Accel = Gyro = Position = BodyQuaternion = tuple
Count = int
shared = runpy.run_path(str(Path(__file__).resolve().parents[1] / "two_wheels_brain.kscene.graph" / "localize.py"))["compute"]


class Location(NamedTuple):
    pos_x: float
    pos_z: float
    yaw_bias: Angle


def compute(fix: Position, attitude: BodyQuaternion, wheel: Angle, pitch: Angle, left: Count, right: Count, *, dt: float) -> Location:
    return shared(fix, attitude, wheel, pitch, {"sample_ns": -1, "ranges": []}, left, right, dt=dt)
