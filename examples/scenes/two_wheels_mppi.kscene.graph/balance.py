"""Reuse the calibrated balance node of the two-wheel reference scene."""
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = AngularSpeed = float
Accel = Gyro = Position = BodyQuaternion = tuple
Count = int
LidarScan = dict
shared = runpy.run_path(str(Path(__file__).resolve().parents[1] / "two_wheels_brain.kscene.graph" / "balance.py"))["compute"]


class Wheels(NamedTuple):
    left_speed: AngularSpeed
    right_speed: AngularSpeed


def compute(throttle: float, turn: float, pitch: Angle, pitch_rate: AngularSpeed, wheel: Angle, wheel_rate: AngularSpeed, *, dt: float) -> Wheels:
    return shared(throttle, turn, pitch, pitch_rate, wheel, wheel_rate, dt=dt)
