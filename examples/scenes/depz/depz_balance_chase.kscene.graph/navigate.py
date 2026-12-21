"""Reactive stereo visual servoing. No pose, route, obstacle map or previous target."""
from math import atan2, cos, hypot, sin
from pathlib import Path
import runpy
from typing import NamedTuple

Angle = float
StereoCamera = dict
vision = runpy.run_path(str(Path(__file__).resolve().parents[1] / "depz_balance_stereo.kscene.graph" / "stereo.py"))
streams = [vision["Stream"](), vision["Stream"]()]


class Output(NamedTuple):
    throttle: float
    turn: float
    visible: float
    range_m: float
    bearing: Angle
    clearance_m: float
    age_s: float


def frame(camera, stream, now):
    data = stream.read(camera["sensor"])
    if data is None or data[0] != camera["sensor"] or not 0 <= now-data[1] <= .32:
        return None
    return data


def measure(data, pitch):
    _, stamp, disparity, fx, base, boxes = data
    left, right = boxes
    height, width = disparity.shape
    cx, cy = .5*(width-1), .5*(height-1)
    q = cos(pitch*.5), 0., 0., sin(pitch*.5)
    # A translucent target has unreliable dense disparity. Triangulate the two
    # green silhouettes and use the remaining dense depth for collision checks.
    target = vision["marker"](boxes,fx,base,cx,cy,q)
    hits = vision["points"](disparity,fx,base,q,left)
    clearance = -1. if hits is None else min((x for x,z in hits if abs(z)<.39 and x>0),default=vision["MAX_DEPTH"])
    if target is not None:
        return atan2(target[1],target[0]), hypot(*target), clearance
    # A clipped silhouette can guide a turn but cannot justify translation.
    angles = [atan2(box[0]-cx,fx) for box in boxes if box is not None]
    return (sum(angles)/len(angles) if angles else None), -1., clearance


def follow(front, rear, pitch, now):
    if front is None:
        return Output(0.,0.,0.,-1.,0.,-1.,-1.)
    angle, distance, clearance = measure(front,pitch)
    age = now-front[1]
    if angle is None:
        # Rotate in place through blind sectors. Never extrapolate a lost target.
        side = 1.
        if rear is not None:
            behind, _, _ = measure(rear,-pitch)
            if behind is not None:
                side = -1. if behind > 0. else 1.
        return Output(0.,.32*side,0.,-1.,0.,clearance,age)
    drive = max(0.,min(.48,.88*(distance-.56),1.3*(clearance-.50)))*max(0.,cos(angle))**4
    turn = max(-.64,min(.64,1.8*angle))
    return Output(drive,turn,1.,distance,angle,clearance,age)


def compute(front: StereoCamera, rear: StereoCamera, pitch: Angle, *, dt: float) -> Output:
    now = kinetica_time_ns*1e-9
    if dt <= 0. or dt > .1 or now < 1.30:
        return Output(0.,0.,0.,-1.,0.,-1.,-1.)
    return follow(frame(front,streams[0],now),frame(rear,streams[1],now),pitch,now)
