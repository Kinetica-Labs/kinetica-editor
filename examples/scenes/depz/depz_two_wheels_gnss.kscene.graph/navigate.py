"""Steer to the goal or hold a stick-commanded heading using two GNSS fixes."""
from math import atan2, cos, hypot, radians, sin
from typing import NamedTuple

Position = tuple
AUTO_DRIVE = 1.30  # 1.0 is full manual stick, or 0.48 m/s at the wheel rim.
STOP_M = 0.035
RESUME_M = 0.055
YAW_RATE = radians(35)
MAX_LEAD = radians(22)


class Command(NamedTuple):
    throttle: float
    turn: float


heading = None
holding = False


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def compute(left_fix: Position, right_fix: Position, goal: Position,
            manual_drive: float, manual_turn: float, auto: float, *, dt: float) -> Command:
    global heading, holding
    if dt <= 0 or dt > 0.1:
        heading, holding = None, False
        return Command(0.0, 0.0)

    # Right antenna on local +Z, forward +X. Positive course turns toward world +Z.
    rx, rz = right_fix[0] - left_fix[0], right_fix[2] - left_fix[2]
    if hypot(rx, rz) < 0.1:
        return Command(0.0, 0.0)
    yaw = atan2(-rx, rz)
    if auto > 0.5:
        heading = None
    elif heading is None and max(abs(manual_drive), abs(manual_turn)) > 0.05:
        heading = yaw
        holding = False

    if heading is not None:
        # Keep the requested bearing when released. Limit wind-up if the wheels slip.
        error = wrap(heading + YAW_RATE * manual_turn * dt - yaw)
        error = max(-MAX_LEAD, min(MAX_LEAD, error))
        heading = wrap(yaw + error)
        drive = manual_drive
    else:
        dx = goal[0] - (left_fix[0] + right_fix[0]) / 2
        dz = goal[2] - (left_fix[2] + right_fix[2]) / 2
        distance = hypot(dx, dz)
        holding = distance <= (RESUME_M if holding else STOP_M)
        if holding:
            return Command(0.0, 0.0)
        error = wrap(atan2(dz, dx) - yaw)
        drive = min(AUTO_DRIVE, 1.60 * distance) * max(0.0, cos(error)) ** 6

    steer = max(-0.85, min(0.85, 2.8 * error))
    # Reserve differential speed for turning on the move. Balance still has priority.
    return Command(drive * (1 - 0.82 * abs(steer)), steer)
