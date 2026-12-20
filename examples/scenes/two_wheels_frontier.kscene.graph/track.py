"""Convert guidance to a joystick command. A separate LQR stabilizes the axle."""
from math import cos, isfinite
from typing import NamedTuple

Angle = float


class Stick(NamedTuple):
    throttle: float
    turn: float


speed = 0.


def compute(error: Angle, distance_m: float, final: float, valid: float,
            speed_mps: float, *, dt: float) -> Stick:
    global speed
    if not 0 < dt <= .1 or not valid or not all(map(isfinite,(error,distance_m,speed_mps))):
        speed = 0.
        return Stick(0.,0.)
    speed += dt/(.2+dt)*(speed_mps-speed)
    direction = (distance_m > 0)-(distance_m < 0)
    turn = max(-.85,min(.85,2.8*error))
    target = min(.50,max(0.,1.2*abs(distance_m)-.45*speed*direction)) if final else .43
    linear = direction*target*max(0.,cos(error))**6*(1.-.82*abs(turn))
    return Stick(.96*linear/.55,turn/.92)
