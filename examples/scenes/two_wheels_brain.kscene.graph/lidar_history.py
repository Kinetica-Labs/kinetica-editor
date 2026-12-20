"""Causal attention over a short, motion-compensated lidar window in axle coordinates."""
from collections import deque
from math import atan2, cos, exp, hypot, isfinite, pi, sin, sqrt


def capture(scan, attitude, x, z):
    """Project obstacle hits into the estimated world frame, never simulator truth."""
    w, i, j, k = attitude
    yaw = atan2(2*(i*k-w*j), 1-2*(j*j+k*k))
    c, s = cos(yaw), sin(yaw)
    pitch = max(-1., min(1., 2*(i*j+w*k)))
    level = sqrt(1.-pitch*pitch)
    hits = []
    ranges = scan["ranges"]
    for n, r in enumerate(ranges):
        if .15 <= r < 4.:
            a = 2*pi*n/len(ranges)-pi
            f, p = (r*cos(a)-.105)*level-.595*pitch, -r*sin(a)
            hits.append((x+c*f-s*p, z+s*f+c*p))
    return scan["sample_ns"], x, z, c, s, hits


def project(hits, pose):
    _, x, z, c, s, _ = pose
    ring = [0.]*36
    for u, v in hits:
        dx, dz = u-x, v-z
        index = round(atan2(c*dz-s*dx, c*dx+s*dz)*18/pi) % 36
        ring[index] = max(ring[index], 1.-hypot(dx,dz)/4.)
    return ring


def candidates(aligned, sector):
    """One query per bearing. Keys use age, angular offset and local agreement."""
    center = aligned[0][1][sector]
    nearby = [row[(sector+d)%36] for _,row in aligned for d in (-1,0,1)]
    median = sorted(nearby)[len(nearby)//2]
    for age, row in aligned:
        for d in (-1,0,1):
            i = (sector+d)%36
            v = row[i]
            gap = abs(v-center)
            local = min(abs(v-row[i-1]),abs(v-row[(i+1)%36]))
            yield (v, age, float(age==0), float(abs(d)), gap, abs(v-median), local,
                   float(v==0), float(center==0 and v>0), float(v==0 and median>0))


class Window:
    def __init__(self, width):
        if width not in (1,6):
            raise ValueError("width")
        self.frames = deque(maxlen=width)

    def push(self, scan, attitude, x, z):
        stamp = scan["sample_ns"]
        if stamp < 0 or self.frames and stamp <= self.frames[0][0]:
            return None
        if self.frames and stamp-self.frames[0][0] > 550_000_000:
            self.frames.clear()
        while self.frames and stamp-self.frames[-1][0] > 1_000_000_000:
            self.frames.pop()
        pose = capture(scan, attitude, x, z)
        self.frames.appendleft(pose)
        return [((stamp-frame[0])*1e-9, project(frame[-1], pose)) for frame in self.frames]


def attend(aligned, weights):
    result = []
    for i in range(36):
        keys = list(candidates(aligned, i))
        scores = [sum(map(float.__mul__, weights, key)) for key in keys]
        peak = max(scores)
        mass = [exp(s-peak) for s in scores]
        result.append(sum(a*k[0] for a,k in zip(mass,keys))/sum(mass))
    return result


def fresh_support(scan, attitude, x, z):
    """Keep close returns backed by a contiguous triple in the current 360-degree scan."""
    ranges = scan["ranges"]
    n = len(ranges)
    if n < 3:
        return [0.]*36
    accepted = [-1.]*n
    for i in range(n):
        a,b,c = ranges[i-2],ranges[i-1],ranges[i]
        if .15 <= b <= 1.3 and .15 <= a and .15 <= c and max(a,b,c)-min(a,b,c) <= .09:
            accepted[i-2],accepted[i-1],accepted[i] = a,b,c
    pose = capture(dict(sample_ns=scan["sample_ns"],ranges=accepted), attitude,x,z)
    return project(pose[-1],pose)


class LidarHistory:
    def __init__(self, config):
        self.window = Window(config["width"])
        self.guard = config.get("guard",False)
        self.weights = [float(v) for v in config["weights"]]
        if len(self.weights) != 10 or any(not isfinite(v) or abs(v)>100 for v in self.weights):
            raise ValueError("invalid lidar filter")
        self.ring = [0.]*36

    def step(self, scan, attitude, x, z):
        aligned = self.window.push(scan, attitude, x, z)
        if aligned:
            self.ring = attend(aligned, self.weights)
            if self.guard:
                current = fresh_support(scan,attitude,x,z)
                self.ring = list(map(max,self.ring,current))
        return self.ring
