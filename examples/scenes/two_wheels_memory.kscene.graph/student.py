"""Causal velocity policies and a geometric check for the local MLP."""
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


HISTORY, GRU, GUARD = 1, 2, 3


def check_network(network):
    kind, layers = network
    shapes = {HISTORY: ((64, 24), (24, 2)), GRU: ((16, 48), (16, 48), (16, 2)),
              GUARD: ((16, 24), (24, 2))}
    if kind not in shapes or len(layers) != len(shapes[kind]):
        raise ValueError("Unknown policy layout")
    for (width, height), (weights, bias) in zip(shapes[kind], layers):
        if len(weights) != height or len(bias) != height or not all(map(isfinite, bias)):
            raise ValueError("Invalid neural layer")
        if any(len(row) != width or not all(map(isfinite, row)) for row in weights):
            raise ValueError("Invalid neural weights")
    return network


def affine(x, layer):
    weights, bias = layer
    return [b + sum(a*v for a, v in zip(row, x)) for row, b in zip(weights, bias)]


def recurrent(x, h, layers):
    # PyTorch GRU packs reset, update and candidate, in that order.
    u, v = affine(x, layers[0]), affine(h, layers[1])
    n = len(h)
    out = []
    for i, old in enumerate(h):
        reset = .5 + .5*tanh(.5*(u[i]+v[i]))
        update = .5 + .5*tanh(.5*(u[i+n]+v[i+n]))
        candidate = tanh(u[i+2*n]+reset*v[i+2*n])
        out.append(update*old+(1.-update)*candidate)
    return out


class Guard:
    """Reject a blocked proposal and use a longer lidar horizon to pick a detour."""
    def __init__(self):
        self.course = None
        self.stamp = -1

    def step(self, command, obs, speed, goal):
        v, w = command
        forward = max(0., speed)
        radius = .50
        brake = .05 + .36*forward + forward**2/2.
        horizon = brake + .43
        obstacles = []
        for bearing, proximity in obs.hits:
            d = 3*(1.-proximity)
            if d <= 2.35+radius+forward*obs.age:
                a = bearing*pi/6 - obs.yaw
                obstacles.append((d*cos(a)-forward*obs.age, d*sin(a)))

        def clearance(angle):
            c, s = cos(angle), sin(angle)
            free = 2.35
            for x, z in obstacles:
                along, side = x*c+z*s, z*c-x*s
                if along > 0 and abs(side) < radius:
                    free = min(free, along-sqrt(radius**2-side**2))
            return free

        desired = .35*w
        straight = clearance(0.)
        if straight >= brake and clearance(desired) >= horizon and (
                self.course is None or clearance(goal) > 1.15):
            self.course = None
            return command
        if self.course is None or obs.stamp != self.stamp:
            # Find a traversable gap, biased toward the goal and then the proposed turn.
            self.stamp = obs.stamp
            previous = self.course
            best = -1e6
            self.course = None
            for k in range(-18, 19):
                a = wrap(goal+k*pi/18)
                free = clearance(a)
                if free < horizon:
                    continue
                score = free + 1.45*cos(a-goal) + .28*cos(a-desired)
                if previous is not None:
                    # Keep passing on one side until the direct route opens.
                    score += 1.15*cos(a+obs.yaw-previous)
                if score > best:
                    best = score
                    self.course = a+obs.yaw
        if self.course is None:
            return Command(0., 0.)
        error = wrap(self.course-obs.yaw)
        cap = max(0., min(1., (straight-brake+.09)/.25))
        # Allow slow forward progress when a blocked policy commands a pivot indefinitely.
        cruise = min(.32, max(v, .23)) if v or w else 0.
        return Command(cruise*cap*max(0., cos(error))**4, max(-W_MAX, min(W_MAX, 3.5*error)))


class Policy:
    def __init__(self):
        self.past = []
        self.guard = Guard()
        self.state = [0.]*16
        self.remaining = 0.
        self.command = Command(0., 0.)

    def step(self, x, network, dt, obs, speed):
        kind, layers = network
        if kind != GUARD:
            self.remaining -= dt
            if self.remaining > 1e-8:
                return self.command
            self.remaining = 1./15
        if kind == HISTORY:
            self.past = [x, *self.past[:9]]
            x = [v for lag in (0, 3, 6, 9) for v in self.past[min(lag, len(self.past)-1)]]
        if kind == GRU:
            self.state = recurrent(x, self.state, layers)
            hidden = self.state
        else:
            hidden = [tanh(v) for v in affine(x, layers[0])]
        linear, angular = affine(hidden, layers[-1])
        self.command = Command(V_MAX*max(0., min(1., linear)), W_MAX*max(-1., min(1., angular)))
        if kind == GUARD:
            return self.guard.step(self.command, obs, speed, atan2(x[1], x[0]))
        return self.command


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
        self.policy = None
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
            self.policy = None
            return Command(0., 0.)
        if distance >= .65:
            if NETWORK is None:
                NETWORK = check_network(json.loads(Path(__file__).with_name("network.json").read_bytes()))
            if self.policy is None:
                self.policy = Policy()
            x_in = features(dx, dz, obs.hits, obs.yaw, speed, obs.rate)
            return self.policy.step(x_in, NETWORK, dt, obs, speed)
        self.policy = None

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
