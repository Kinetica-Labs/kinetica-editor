"""Track the pilot's heading request, reserving wheel authority for balance."""
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = AngularSpeed = float
BodyQuaternion = tuple
root = Path(__file__).resolve().parents[1]
steering = runpy.run_path(str(root/"two_wheels_route.kscene.graph"/"steering.py"))["Steering"](True)
drive = runpy.run_path(str(root/"two_wheels_route.kscene.graph"/"drive.py"), init_globals={"CORRIDOR": True})
shared = runpy.run_path(str(root/"two_wheels_brain.kscene.graph"/"balance.py"), init_globals={
    "STICK_MPS": drive["LINEAR"], "STICK_RADPS": drive["ANGULAR"],
})["compute"]


class Wheels(NamedTuple):
    left_speed: AngularSpeed
    right_speed: AngularSpeed


def compute(throttle: float, turn: float, pitch: Angle, pitch_rate: AngularSpeed, wheel: Angle,
            wheel_rate: AngularSpeed, attitude: BodyQuaternion, *, dt: float) -> Wheels:
    command = steering.command(throttle, turn, attitude, pitch, dt)
    return shared(throttle, command, pitch, pitch_rate, wheel, wheel_rate, dt=dt)
