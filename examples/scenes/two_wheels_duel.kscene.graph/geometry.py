"""Drive B by locally fitting both walls and closing the course loop without learned weights."""
from math import atan, atan2, cos, isfinite, pi, remainder, sin, sqrt, tau
from typing import NamedTuple

LidarScan = dict
BodyQuaternion = tuple


class Stick(NamedTuple):
    throttle: float
    turn: float


def wall(points):
    # Ridge-regularized quadratic in the predicted lane frame. Prefer near returns.
    if len(points) < 4:
        return None
    rows = [[0.]*4 for _ in range(3)]
    for u, v in points:
        r = (1., u, .5*u*u, v)
        weight = 1./(1.+(u/.6)**4)
        for i in range(3):
            for j in range(4):
                rows[i][j] += weight*r[i]*r[j]
    rows[1][1] += .025
    rows[2][2] += .008
    for i in range(3):
        scale = rows[i][i]
        rows[i] = [x/scale for x in rows[i]]
        for j in range(3):
            if j != i:
                rows[j] = [x-rows[j][i]*y for x,y in zip(rows[j],rows[i])]
    return [r[-1] for r in rows]


def centre(scan, pitch, angle):
    if len(scan["ranges"]) != 61 or scan.get("fov_h_deg",180) != 180:
        return None
    sides = [[],[]]
    c, s = cos(angle), sin(angle)
    level = sqrt(max(0.,1-pitch*pitch))
    for i, length in enumerate(scan["ranges"]):
        if not .15 <= length < 2.1:
            continue
        az = (30-i)*pi/60
        x, z = length*cos(az)*level-.595*pitch, length*sin(az)
        u, v = x*c-z*s, x*s+z*c
        if -.5 <= u <= 1.05 and abs(v) > .1:
            sides[v>0].append((u,v))
    a, b = map(wall,sides)
    if a is None or b is None:
        return None
    # Centre of two variable-width boundaries; reject implausible widths.
    if not .68 < b[0]-a[0] < 2.1:
        return None
    shift, slope, bend = [(l+r)*.5 for l,r in zip(a,b)]
    return -shift, angle-atan(slope), max(-1.,min(1.,bend))


previous = estimate = None
stamp = -1
age = 0.


def compute(scan: LidarScan, attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Stick:
    global previous, estimate, stamp, age
    if not 0 < dt <= .1 or not all(map(isfinite, (*attitude,speed_mps))):
        previous = estimate = None
        stamp = -1
        age = 0.
        return Stick(0.,0.)
    w,x,y,z = attitude
    yaw = atan2(2*(x*z-w*y),1-2*(y*y+z*z))
    delta = 0. if previous is None else remainder(yaw-previous,tau)
    previous = yaw
    age += dt
    if estimate is not None:
        d,a,k = estimate
        ds = dt*speed_mps*cos(a)/max(.4,1-d*k)
        estimate = d+dt*speed_mps*sin(a), a+delta-k*ds, k
    if scan["sample_ns"] > stamp:
        stamp = scan["sample_ns"]
        measurement = centre(scan,2*(x*y+w*z),estimate[1] if estimate else 0.)
        if measurement is not None:
            estimate, age = measurement, 0.
    if estimate is None or age > .5:
        estimate = None
        return Stick(0.,0.)
    d,a,k = estimate
    velocity = max(.48,1.04-.32*abs(k)-.66*abs(a)-.68*abs(d))
    rate = speed_mps*k - 3.3*a - 3.2*d
    return Stick(velocity/1.28,max(-1.,min(1.,rate/1.08)))
