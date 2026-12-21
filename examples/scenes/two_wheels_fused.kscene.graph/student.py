"""Distilled slalom directions from filtered lidar, GNSS and IMU. No planner at runtime."""
import json
from math import atan2, cos, exp, hypot, isfinite, pi, sin, sqrt, tanh
from pathlib import Path
from typing import NamedTuple

Position = BodyQuaternion = tuple
LidarScan = dict
NETWORK = None
BINS = [(cos(i*pi/8), sin(i*pi/8)) for i in range(16)]


class Command(NamedTuple):
    throttle: float
    turn: float


def yaw_of(attitude):
    w, x, y, z = attitude
    return atan2(2*(x*z-w*y), 1-2*(y*y+z*z))


def points(ranges, attitude):
    # Correct sensor offset and pitch, then rotate into the GNSS frame.
    w, x, y, z = attitude
    pitch = min(1., max(-1., 2*(x*y+w*z)))
    level = sqrt(1 - pitch*pitch)
    yaw = yaw_of(attitude)
    c, s = cos(yaw), sin(yaw)
    hits = []
    for i, r in enumerate(ranges):
        if .15 <= r < 12.:
            a = 2*pi*i/len(ranges) - pi
            f = (r*cos(a) - .105)*level - .595*pitch
            p = -r*sin(a)
            hits.append((c*f-s*p, s*f+c*p))
    return hits


def features(dx, dz, hits, ox=0., oz=0.):
    # A virtual lateral offset is used only to augment teaching examples.
    sectors = [3.] * 12
    for x, z in hits:
        x, z = x-ox, z-oz
        i = round(atan2(z, x) * 6/pi) % 12
        sectors[i] = min(sectors[i], hypot(x, z))
    return [(dx-ox)/4., (dz-oz)/1.5] + [1.-r/3 for r in sectors]


def check_network(network):
    # Reject corrupt exports before zip can silently truncate a layer.
    width = 14
    for weights, bias in network:
        if not bias or len(weights) != len(bias) or not all(map(isfinite, bias)):
            raise ValueError("Invalid neural layer")
        if any(len(row) != width or not all(map(isfinite, row)) for row in weights):
            raise ValueError("Invalid neural weights")
        width = len(bias)
    if width != len(BINS):
        raise ValueError("Expected 16 direction logits")
    return network


def infer(values, network):
    for i, (weights, bias) in enumerate(network):
        values = [b + sum(a*x for a, x in zip(row, values)) for row, b in zip(weights, bias)]
        if i+1 < len(network):
            values = [tanh(v) for v in values]
    peak = max(values)
    # The common softmax denominator cancels in atan2.
    x = z = 0.
    for (c, s), logit in zip(BINS, values):
        weight = exp(logit - peak)
        x += c * weight
        z += s * weight
    return atan2(z, x)


class Pilot:
    def __init__(self):
        self.stamp = -1
        self.age = 1.
        self.prev = None
        self.vx = self.vz = 0.
        self.holding = False

    def step(self, fix, goal, scan, attitude, dt):
        global NETWORK
        x, _, z = fix
        dx, dz = goal[0] - x, goal[2] - z
        if self.prev:
            alpha = dt / (.18 + dt)
            self.vx += alpha * ((x-self.prev[0])/dt - self.vx)
            self.vz += alpha * ((z-self.prev[1])/dt - self.vz)
        self.prev = x, z
        self.age += dt
        if scan["sample_ns"] > self.stamp:
            self.stamp, self.age = scan["sample_ns"], 0.
            self.hits = points(scan["ranges"], attitude)
        distance = hypot(dx, dz)
        self.holding = distance <= (.022 if self.holding else .009)
        if self.age > .55 or self.holding or max(abs(x), abs(z), abs(goal[0]), abs(goal[2])) > 19:
            return Command(0., 0.)
        if NETWORK is None:
            NETWORK = check_network(json.loads(Path(__file__).with_name("network.json").read_bytes()))
        # The network selects a course. Retain explicit low-speed docking and braking.
        docking = distance < .65
        course = atan2(dz, dx) if docking else infer(features(dx, dz, self.hits), NETWORK)
        error = course - yaw_of(attitude)
        reverse = distance < .3 and cos(error) < 0.
        if reverse:
            error += pi
        error = atan2(sin(error), cos(error))
        turn = max(-.85, min(.85, 2.8 * error))
        speed = .46
        if docking:
            closing = (dx*self.vx + dz*self.vz) / distance
            speed = min(speed, max(0., 1.2*distance - .6*closing))
        speed *= max(0., cos(error))**6 * (1 - .82*abs(turn))
        return Command(-speed if reverse else speed, turn)


pilot = Pilot()


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan, attitude: BodyQuaternion,
            *, dt: float) -> Command:
    global pilot
    fix = (pos_x, 0., pos_z)
    if not 0 < dt <= .1 or not all(map(isfinite, (*fix, *goal, *attitude))):
        pilot = Pilot()
        return Command(0., 0.)
    return pilot.step(fix, goal, scan, attitude, dt)
