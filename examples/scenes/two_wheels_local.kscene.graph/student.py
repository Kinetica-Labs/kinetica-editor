"""Local velocity policy. Learn in the robot frame, preserve independent docking and balance."""
import json
from math import atan2, cos, hypot, isfinite, pi, sin, sqrt, tanh
from pathlib import Path
from typing import NamedTuple

Position = BodyQuaternion = tuple
LidarScan = dict
AngularSpeed = float
NETWORK = None
V_MAX = .46 * .96
W_MAX = .85 * 2.22


class Command(NamedTuple):
    linear_mps: float
    yaw_rate: AngularSpeed


def yaw_of(q):
    w, x, y, z = q
    return atan2(2*(x*z-w*y), 1-2*(y*y+z*z))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def points(ranges, q):
    # Store bearings at the scan time, rotate them back on every control tick.
    w, x, y, z = q
    pitch = min(1., max(-1., 2*(x*y+w*z)))
    level = sqrt(1-pitch*pitch)
    yaw = yaw_of(q)
    hits = []
    for i, r in enumerate(ranges):
        if .15 <= r < 4.:
            a = 2*pi*i/len(ranges) - pi
            f, p = (r*cos(a)-.105)*level - .595*pitch, -r*sin(a)
            d = hypot(f, p)
            if d < 3.:
                hits.append(((atan2(p, f)+yaw)*6/pi, 1.-d/3.))
    return hits


def features(dx, dz, hits, yaw, speed, rate):
    # Forward, right, 12 relative obstacle sectors, signed speed and yaw rate.
    c, s = cos(yaw), sin(yaw)
    scale = 1./max(1., hypot(dx, dz))
    ring = [0.]*12
    offset = yaw*6/pi
    for bearing, proximity in hits:
        i = round(bearing-offset) % 12
        ring[i] = max(ring[i], proximity)
    return [(dx*c+dz*s)*scale, (dz*c-dx*s)*scale, *ring, speed/.96, rate/2.22]


def check_network(network):
    width = 16
    for weights, bias in network:
        if not bias or len(weights) != len(bias) or not all(map(isfinite, bias)):
            raise ValueError("Invalid neural layer")
        if any(len(row) != width or not all(map(isfinite, row)) for row in weights):
            raise ValueError("Invalid neural weights")
        width = len(bias)
    if width != 2:
        raise ValueError("Expected linear and angular commands")
    return network


def infer(values, network):
    for i, (weights, bias) in enumerate(network):
        values = [b + sum(a*x for a, x in zip(row, values)) for row, b in zip(weights, bias)]
        if i+1 < len(network):
            values = [tanh(v) for v in values]
    return Command(V_MAX*max(0., min(1., values[0])), W_MAX*max(-1., min(1., values[1])))


class Observer:
    def __init__(self):
        self.stamp, self.age = -1, 1.
        self.hits = []
        self.yaw, self.rate = None, 0.

    def step(self, scan, attitude, dt):
        yaw = yaw_of(attitude)
        if self.yaw is not None and dt > 0:
            self.rate += (wrap(yaw-self.yaw) - dt*self.rate)/(.08+dt)
        self.yaw = yaw
        self.age += dt
        if scan["sample_ns"] > self.stamp:
            self.stamp, self.age = scan["sample_ns"], 0.
            self.hits = points(scan["ranges"], attitude)


class Pilot:
    def __init__(self):
        self.observer = Observer()
        self.prev = None
        self.vx = self.vz = 0.
        self.holding = False

    def step(self, x, z, goal, scan, attitude, speed, dt):
        global NETWORK
        dx, dz = goal[0]-x, goal[2]-z
        if self.prev:
            alpha = dt / (.18+dt)
            self.vx += alpha*((x-self.prev[0])/dt - self.vx)
            self.vz += alpha*((z-self.prev[1])/dt - self.vz)
        self.prev = x, z
        obs = self.observer
        obs.step(scan, attitude, dt)
        distance = hypot(dx, dz)
        self.holding = distance <= (.022 if self.holding else .009)
        if obs.age > .55 or self.holding or max(abs(x), abs(z), abs(goal[0]), abs(goal[2])) > 19:
            return Command(0., 0.)
        if distance >= .65:
            if NETWORK is None:
                NETWORK = check_network(json.loads(Path(__file__).with_name("network.json").read_bytes()))
            return infer(features(dx, dz, obs.hits, obs.yaw, speed, obs.rate), NETWORK)

        # Same approach and braking rule as the world-frame teacher.
        error = atan2(dz, dx)-obs.yaw
        reverse = distance < .3 and cos(error) < 0.
        error = wrap(error + (pi if reverse else 0.))
        turn = max(-.85, min(.85, 2.8*error))
        closing = (dx*self.vx+dz*self.vz)/distance
        throttle = min(.46, max(0., 1.2*distance-.6*closing))
        throttle *= max(0., cos(error))**6*(1-.82*abs(turn))
        return Command((-.96 if reverse else .96)*throttle, 2.22*turn)


pilot = Pilot()


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan,
            attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Command:
    global pilot
    if not 0 < dt <= .1 or not all(map(isfinite, (pos_x, pos_z, *goal, *attitude, speed_mps))):
        pilot = Pilot()
        return Command(0., 0.)
    return pilot.step(pos_x, pos_z, goal, scan, attitude, speed_mps, dt)
