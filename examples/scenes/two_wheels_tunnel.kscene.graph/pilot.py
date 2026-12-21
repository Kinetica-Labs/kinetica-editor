"""Drive from recent lidar scans and use the last road preview while braking."""
import hashlib
import json
import runpy
from math import atan2, cos, exp, isfinite, remainder, sin, tau
from operator import mul
from pathlib import Path
from typing import NamedTuple

LidarScan = dict
BodyQuaternion = tuple
KINETICA_LAYERS = (7, 24, 16, 2)
KINETICA_WEIGHT_TEST = True
here = Path(__file__).resolve().parent
policy = runpy.run_path(str(here.parent/"two_wheels_route.kscene.graph"/"policy.py"), init_globals={
    "CORRIDOR": True, "KINETICA_LAYERS": KINETICA_LAYERS,
    "KINETICA_WEIGHT_MODE": globals().get("KINETICA_WEIGHT_MODE","trained"),
})
params = (here/"encoder.json").read_bytes()
encoder = runpy.run_path(str(here/"encoder.py"))["Encoder"](json.loads(params))
KINETICA_WEIGHTS = policy["KINETICA_WEIGHTS"]
preview_data = (here/"preview.json").read_bytes()
preview = json.loads(preview_data)
if preview["encoder"] != hashlib.sha256(params).hexdigest():
    raise ValueError("The turn preview requires the matching lidar encoder")
if (not 0 < preview["step_m"] <= .30 or len(preview["weights"]) != 5
        or any(len(row) != 130 or not all(map(isfinite, row)) for row in preview["weights"])):
    raise ValueError("Invalid turn preview")
KINETICA_WEIGHT_ID = hashlib.sha256(params+preview_data+policy["KINETICA_WEIGHT_ID"].encode()).hexdigest()
MAX_TRAVEL = preview["step_m"]*(len(preview["weights"])-1)


class Stick(NamedTuple):
    throttle: float
    turn: float


def channels(scan):
    ranges = scan["ranges"]
    if (len(ranges) != 61 or scan.get("rays_h",61) != 61 or scan.get("fov_h_deg",180.) != 180.):
        return None
    mask = [float(.15 <= x < 2.1) for x in ranges]
    if sum(mask[:30]) < 3 or sum(mask[31:]) < 3:
        return None
    return [[x-1 if m else 0. for x,m in zip(ranges,mask)],mask]


previous = estimate = None
stamp = -1
yaw_rate = age = travel = rotation = 0.
forecast = None
speed = 0.


def preview_turn(features, tilt):
    # Tangents relative to the last observed robot frame, every 30 cm.
    x = features+[tilt, 1.]
    return [sum(map(mul, row, x)) for row in preview["weights"]]


def coast_turn(angles, distance, yaw_change, velocity):
    # Follow the visible arc while the balance controller decelerates the axle.
    step = preview["step_m"]
    i = min(int(distance/step), len(angles)-2)
    curvature = max(-1., min(1., (angles[i+1]-angles[i])/step))
    target = angles[i]+curvature*(distance-i*step)
    error = remainder(target-yaw_change, tau)
    rate = velocity*curvature+2.4*error
    return max(-1., min(1., rate/1.08))


def decide(d, a, k, speed_mps, yaw_rate):
    # Constant-curvature extrapolation to the policy's second curvature channel.
    return policy["infer"](d,a,k,k,speed_mps,yaw_rate)


def compute(scan: LidarScan, attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Stick:
    global previous, estimate, stamp, yaw_rate, age, travel, rotation, kinetica_frame
    global forecast, speed
    if (not 0 < dt <= .1 or not all(map(isfinite, (*attitude, speed_mps)))
            or not .95 < sum(q*q for q in attitude) < 1.05):
        previous = estimate = kinetica_frame = forecast = None
        stamp = -1
        yaw_rate = age = travel = rotation = speed = 0.
        encoder.history.clear()
        return Stick(0.,0.)
    w, x, y, z = attitude
    yaw = atan2(2*(x*z-w*y), 1-2*(y*y+z*z))
    delta = 0. if previous is None else remainder(yaw-previous,tau)
    previous = yaw
    yaw_rate += (1-exp(-dt/.05))*(delta/dt-yaw_rate)
    speed += (1-exp(-dt/.06))*(speed_mps-speed)
    age += dt
    travel += speed_mps*dt
    rotation += delta
    if estimate is not None:
        d, a, k, half = estimate
        ds = dt*speed_mps*cos(a)/max(.4,1-d*k)
        estimate = d+dt*speed_mps*sin(a), a+delta-k*ds, k, half
    if scan["sample_ns"] > stamp:
        stamp = scan["sample_ns"]
        rays = channels(scan)
        if rays is not None:
            # The GRU was trained on adjacent scans, not long blind displacements.
            if age > .5:
                encoder.history.clear()
            tilt = 6*(x*y+w*z)
            estimate = encoder.step(rays,[tilt,5*travel,5*rotation])
            forecast = None
            if globals().get("KINETICA_WEIGHT_MODE", "trained") == "trained" and speed > .1:
                forecast = preview_turn(encoder.history[-1][0], tilt)
            age = travel = rotation = 0.
    if age > .5:
        encoder.history.clear()
    if age > .28:
        # Zero forward request does not mean zero measured speed. Keep steering
        # only during the bounded roll-out, never accelerate on extrapolated data.
        kinetica_frame = None
        if forecast is None or age >= 1.65 or speed <= .04 or not 0 <= travel < MAX_TRAVEL:
            forecast = estimate = None
            return Stick(0., 0.)
        return Stick(0., coast_turn(forecast, travel, rotation, speed))
    if estimate is None:
        estimate = kinetica_frame = None
        encoder.history.clear()
        return Stick(0.,0.)
    d,a,k,half = estimate
    axes, kinetica_frame = decide(d,a,k,speed_mps,yaw_rate)
    if kinetica_frame is None:
        return Stick(*axes)
    kinetica_frame["inputs"][4] = "κ (+20 см) ≈ κ"
    kinetica_frame["label"] = f"Δ {100*d:+.1f} cm   W {2*half:.2f} m"
    kinetica_frame["stages"] = encoder.stages
    kinetica_frame["kernels"] = [(5,2,2), (5,2,2)]
    return Stick(*axes)
