"""Reuse the calibrated fusion node of the two-wheel reference scene."""
import os
import runpy
from pathlib import Path
from typing import NamedTuple

Angle = AngularSpeed = float
Accel = Gyro = Position = BodyQuaternion = tuple
Count = int
LidarScan = dict
observer = None
if globals().get("KINETICA_LIBRARY") and os.environ.get("KE_SPRINT_PYTHON") != "1":
    from kinetica._sprint import AxleObserver
    observer = AxleObserver(KINETICA_LIBRARY, "ekf")
else:
    reference = Path(__file__).resolve().parents[1] / "two_wheels_brain.kscene.graph" / "fusion.py"
    estimate_state = runpy.run_path(str(reference))["compute"]


class State(NamedTuple):
    pitch: Angle
    pitch_rate: AngularSpeed
    wheel: Angle
    wheel_rate: AngularSpeed
    speed_mps: float


def compute(accel: Accel, gyro: Gyro, left: Count, right: Count, *, dt: float) -> State:
    if observer is not None:
        return State(*observer.step(accel, gyro, left + right, dt))
    return estimate_state(accel, gyro, left, right, dt=dt)
