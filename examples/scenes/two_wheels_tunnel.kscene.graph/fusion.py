"""Reuse the calibrated fusion node of the two-wheel reference scene."""
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = AngularSpeed = float
Accel = Gyro = Position = BodyQuaternion = tuple
Count = int
LidarScan = dict
shared = runpy.run_path(str(Path(__file__).resolve().parents[1] / "two_wheels_brain.kscene.graph" / "fusion.py"))["compute"]


class State(NamedTuple):
    pitch: Angle
    pitch_rate: AngularSpeed
    wheel: Angle
    wheel_rate: AngularSpeed
    speed_mps: float


def compute(accel: Accel, gyro: Gyro, left: Count, right: Count, *, dt: float) -> State:
    return shared(accel, gyro, left, right, dt=dt)
