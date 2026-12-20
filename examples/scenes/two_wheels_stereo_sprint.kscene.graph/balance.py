"""Track the pilot's heading request, reserving wheel authority for balance."""
import os
import runpy
from pathlib import Path
from typing import Annotated, NamedTuple

Angle = AngularSpeed = float
BodyQuaternion = tuple
root = Path(__file__).resolve().parents[1]
steering = runpy.run_path(str(root/"two_wheels_route.kscene.graph"/"steering.py"))["Steering"](True)
native = globals().get("KINETICA_LIBRARY") and os.environ.get("KE_SPRINT_PYTHON") != "1"
if native and os.environ.get("KE_STEERING_PYTHON") != "1":
    from kinetica.steering import HeadingControl
    steering = HeadingControl(KINETICA_LIBRARY, steering.mode, steering.scale)
drive = runpy.run_path(str(root/"two_wheels_route.kscene.graph"/"drive.py"), init_globals={"CORRIDOR": True})
if native:
    from kinetica._sprint import BalanceControl
    compute_wheel_rates = BalanceControl(KINETICA_LIBRARY, drive["LINEAR"], drive["ANGULAR"])
else:
    compute_wheel_rates = runpy.run_path(str(root/"two_wheels_brain.kscene.graph"/"balance.py"), init_globals={
        "STICK_MPS": drive["LINEAR"], "STICK_RADPS": drive["ANGULAR"],
    })["compute"]


class Wheels(NamedTuple):
    left_speed: AngularSpeed
    right_speed: AngularSpeed


def compute(throttle: Annotated[float, "drive.throttle"], turn: Annotated[float, "drive.turn"],
            pitch: Angle, pitch_rate: AngularSpeed, wheel: Angle,
            wheel_rate: AngularSpeed, attitude: BodyQuaternion, *, dt: float) -> Wheels:
    turn_command = steering.command(throttle, turn, attitude, pitch, dt)
    return Wheels(*compute_wheel_rates(throttle, turn_command, pitch, pitch_rate, wheel, wheel_rate, dt=dt))
