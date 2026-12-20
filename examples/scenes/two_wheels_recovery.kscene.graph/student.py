"""Score courses relative to the goal from a single filtered scan. No training packages needed."""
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


class Output(NamedTuple):
    linear_mps: float
    yaw_rate: AngularSpeed
    angle_norm: float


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
            if d < 4.:
                hits.append(((atan2(p, f)+yaw)*6/pi, 1.-d/4.))
    return hits


# Each candidate sees the same ring, cyclically shifted to its direction of travel.
N = 36
ANGLES = [2*pi*i/N for i in range(N)]
VECTORS = [(cos(a), sin(a)) for a in ANGLES]


def ring_of(hits, bearing):
    ring = [0.]*N
    for angle, near in hits:
        i = round((angle*pi/6-bearing)*N/(2*pi)) % N
        ring[i] = max(ring[i], near)
    return ring


def candidates(ring, distance):
    scale = min(1., distance/4.)
    return [ring[i:]+ring[:i]+[c, -s, scale] for i, (c, s) in enumerate(VECTORS)]


DIRECT, GUARDED, SOFT = 0, 1, 2


class Approach(NamedTuple):
    gain: float
    brake: float
    steering: float
    reverse_m: float
    stop_m: float
    resume_m: float
    yaw_soft_m: float


def approach_settings(values):
    settings = Approach(*values)
    bounds = ((.4, 3.), (0., 1.5), (1., 5.), (.1, .55), (.005, .035), (.01, .08), (0., .20))
    if any(type(x) not in (float, int) or not lo <= x <= hi
           for x, (lo, hi) in zip(settings, bounds)) or settings.stop_m >= settings.resume_m:
        raise ValueError("Invalid approach settings")
    return settings


DEFAULT_APPROACH = Approach(1.2, .6, 2.8, .30, .009, .022, 0.)


def check_network(network):
    if len(network) not in (2, 3):
        raise ValueError("Invalid policy header")
    mode, layers = network[:2]
    shapes = ((N+3, 32), (32, 16), (16, 1))
    if mode not in (DIRECT, GUARDED, SOFT) or len(layers) != len(shapes):
        raise ValueError("Invalid policy header")
    for (width, height), (weights, bias) in zip(shapes, layers):
        if len(weights) != height or len(bias) != height or not all(map(isfinite, bias)):
            raise ValueError("Invalid neural layer")
        if any(len(row) != width or not all(map(isfinite, row)) for row in weights):
            raise ValueError("Invalid neural weights")
    if len(network) == 3:
        return mode, layers, approach_settings(network[2])
    return network


def score(x, layers):
    for w, b in layers[:-1]:
        x = [tanh(a+sum(k*v for k, v in zip(row, x))) for a, row in zip(b, w)]
    w, b = layers[-1]
    return b[0]+sum(k*v for k, v in zip(w[0], x))


def direction_scores(hits, bearing, distance, layers):
    ring = ring_of(hits, bearing)
    return [score(x, layers) for x in candidates(ring, distance)]


def decode_angle(scores, bearing, yaw, previous):
    # Do not average directions on opposite sides of an obstacle.
    def utility(i):
        a = bearing+ANGLES[i]
        keep = .11*cos(a-previous) if previous is not None else 0.
        return scores[i]+keep+.035*cos(a-yaw)
    index = max(range(N), key=utility)
    return wrap(bearing+ANGLES[index]-yaw)/pi


def steer(error, smooth):
    # Preserve the exact small-signal slope. Join the symmetric tails with matching derivatives.
    u = 2.8*error
    if not smooth:
        return max(-.85, min(.85, u))
    if abs(u) <= .425:
        return u
    magnitude = .425*(1.+tanh((abs(u)-.425)/.425))
    return magnitude if u > 0. else -magnitude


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
            d = 4*(1.-proximity)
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
        self.course = None
        self.stamp = -1
        self.guard = Guard()

    def step(self, dx, dz, network, obs, speed):
        mode, layers = network[:2]
        bearing = atan2(dz, dx)
        if self.course is None or obs.stamp != self.stamp:
            self.stamp = obs.stamp
            scores = direction_scores(obs.hits, bearing, hypot(dx, dz), layers)
            angle = decode_angle(scores, bearing, obs.yaw, self.course)
            self.course = wrap(obs.yaw+pi*angle)
        error = wrap(self.course-obs.yaw)
        turn = steer(error, mode == SOFT)
        v = V_MAX * max(0., cos(error))**6 * (1.-.82*abs(turn))
        command = Command(v, 2.22*turn)
        if mode == GUARDED:
            return self.guard.step(command, obs, speed, wrap(bearing-obs.yaw))
        return command


class Observer:
    def __init__(self):
        self.stamp, self.age = -1, 1.
        self.hits = []
        self.yaw = None

    def step(self, scan, attitude, dt):
        self.yaw = yaw_of(attitude)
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
        if NETWORK is None:
            NETWORK = check_network(json.loads(Path(__file__).with_name("network.json").read_bytes()))
        settings = NETWORK[2] if len(NETWORK) == 3 else DEFAULT_APPROACH
        self.holding = distance <= (settings.resume_m if self.holding else settings.stop_m)
        if obs.age > .55 or self.holding or max(abs(x), abs(z), abs(goal[0]), abs(goal[2])) > 19:
            self.policy = None
            return Command(0., 0.)
        if distance >= .65:
            if self.policy is None:
                self.policy = Policy()
            return self.policy.step(dx, dz, NETWORK, obs, speed)
        self.policy = None

        # Soften bearing feedback near the goal, where position noise dominates the angle.
        error = atan2(dz, dx)-obs.yaw
        reverse = distance < settings.reverse_m and cos(error) < 0.
        error = wrap(error + (pi if reverse else 0.))
        authority = distance / max(distance, settings.yaw_soft_m)
        turn = max(-.85, min(.85, settings.steering*error*authority))
        closing = (dx*self.vx+dz*self.vz)/distance
        throttle = min(.46, max(0., settings.gain*distance-settings.brake*closing))
        throttle *= max(0., cos(error))**6*(1-.82*abs(turn))
        return Command((-.96 if reverse else .96)*throttle, 2.22*turn)


pilot = Pilot()


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan,
            attitude: BodyQuaternion, speed_mps: float, *, dt: float) -> Output:
    global pilot
    if not 0 < dt <= .1 or not all(map(isfinite, (pos_x, pos_z, *goal, *attitude, speed_mps))):
        pilot = Pilot()
        return Output(0., 0., 0.)
    command = pilot.step(pos_x, pos_z, goal, scan, attitude, speed_mps, dt)
    # This diagnostic is the chosen course error before any safety override.
    angle = wrap(pilot.policy.course-pilot.observer.yaw)/pi if pilot.policy else 0.
    return Output(command.linear_mps, command.yaw_rate, angle)
