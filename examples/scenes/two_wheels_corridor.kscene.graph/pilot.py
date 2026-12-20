"""Estimate the local lane from a roof lidar and apply the shared driving policy."""
from math import atan2, cos, exp, hypot, isfinite, remainder, sin, sqrt, tau
from pathlib import Path
import runpy
from typing import NamedTuple

LidarScan = dict
BodyQuaternion = tuple
KINETICA_LAYERS = (7, 24, 16, 2)
KINETICA_WEIGHT_TEST = True
HALF_WIDTH = .80
# Static calibrations for the two shipped presets on editors predating scan geometry.
LEGACY_FOV = {360: 360., 91: 270.}
root = Path(__file__).resolve().parents[1] / "two_wheels_route.kscene.graph"
policy = runpy.run_path(str(root/"policy.py"), init_globals={
    "CORRIDOR": True,
    "KINETICA_LAYERS": KINETICA_LAYERS,
    "KINETICA_WEIGHT_MODE": globals().get("KINETICA_WEIGHT_MODE", "trained"),
})
KINETICA_WEIGHTS = policy["KINETICA_WEIGHTS"]
KINETICA_WEIGHT_ID = policy["KINETICA_WEIGHT_ID"]


class Stick(NamedTuple):
    throttle: float
    turn: float


def solve(matrix):
    """Four parameter linear least squares, with partial pivoting."""
    for j in range(4):
        p = max(range(j, 4), key=lambda i: abs(matrix[i][j]))
        matrix[j], matrix[p] = matrix[p], matrix[j]
        pivot = matrix[j][j]
        if abs(pivot) < 1e-6:
            return None
        matrix[j] = [x/pivot for x in matrix[j]]
        for i in range(4):
            if i != j:
                matrix[i] = [x-matrix[i][j]*y for x, y in zip(matrix[i], matrix[j])]
    return [row[-1] for row in matrix]


def lane(ranges, pitch_sin, angle, fov_deg=360.):
    # The lidar is centred 0.595 m above the axle. Project returns onto the floor.
    level = sqrt(max(0., 1-pitch_sin**2))
    n = len(ranges)
    if n < 16 or not 0 < fov_deg <= 360:
        return None
    span = tau*fov_deg/360.
    intervals = n if fov_deg == 360 else n-1
    points = []
    for i, r in enumerate(ranges):
        if .15 <= r < 1.7:
            az = span*(i/intervals-.5)
            points.append((r*cos(az)*level-.595*pitch_sin, -r*sin(az)))
    # Approximate the walls by two concentric arcs, including their straight limit.
    # In tangent coordinates X,Y each wall b obeys Y-b = k*(X²+Y²-b²)/2.
    for _ in range(2):
        c, s = cos(angle), sin(angle)
        mat = [[0.]*5 for _ in range(4)]
        count = [0, 0]
        for x, z in points:
            side = x*s + z*c
            if abs(x*c-z*s) > .60 or abs(side) < .16:
                continue
            count[side > 0] += 1
            b = HALF_WIDTH if side > 0 else -HALF_WIDTH
            row = (x, z, 1., (b*b-x*x-z*z)/2, b)
            for i in range(4):
                for j in range(5):
                    mat[i][j] += row[i]*row[j]
        if min(count) < 8:
            return None
        fit = solve(mat)
        if fit is None:
            return None
        a, b, offset, k = fit
        angle = atan2(a, b)
    return 2*offset/(1+hypot(a, b)), angle, max(-1.2, min(1.2, k))


previous = estimate = None
stamp = -1
yaw_rate = age = 0.


def compute(scan: LidarScan, attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Stick:
    global previous, yaw_rate, stamp, estimate, age, kinetica_frame
    if not 0 < dt <= .1 or not all(map(isfinite, (*attitude, speed_mps))):
        previous = estimate = kinetica_frame = None
        yaw_rate = age = 0.
        stamp = -1
        return Stick(0., 0.)
    w, i, j, k = attitude
    yaw = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
    delta = 0. if previous is None else remainder(yaw-previous, tau)
    previous = yaw
    yaw_rate += (1-exp(-dt/.05))*(delta/dt-yaw_rate)
    age += dt
    if estimate is not None:
        # Transport the observed arc between 5.5 Hz scans with measured odometry.
        d, a, curvature = estimate
        ds = dt*speed_mps*cos(a)/max(.4, 1-d*curvature)
        estimate = d+dt*speed_mps*sin(a), a+delta-curvature*ds, curvature
    if scan["sample_ns"] > stamp:
        stamp = scan["sample_ns"]
        ranges = scan["ranges"]
        fov = scan.get("fov_h_deg", LEGACY_FOV.get(len(ranges), 0.))
        observation = None
        if scan.get("rays_h", len(ranges)) == len(ranges):
            observation = lane(ranges, 2*(i*j+w*k), estimate[1] if estimate else 0., fov)
        if observation is not None:
            estimate, age = observation, 0.
    if estimate is None or age > .5:
        estimate = kinetica_frame = None
        return Stick(0., 0.)
    d, a, curvature = estimate
    command, kinetica_frame = policy["infer"](d, a, curvature, curvature, speed_mps, yaw_rate)
    return Stick(*command)
