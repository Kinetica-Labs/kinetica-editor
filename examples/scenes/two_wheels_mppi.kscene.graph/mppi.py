"""Local MPPI teacher. Only observations available through the graph enter this node."""
from math import atan2, cos, exp, hypot, isfinite, pi, remainder, sin, sqrt
from pathlib import Path
from random import Random
import runpy
from typing import NamedTuple

Position = BodyQuaternion = tuple
Angle = float
LidarScan = dict
KINETICA_PATHS = True
# Share the sensor map and heading convention. No checkpoint or neural inference.
reference = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                           "two_wheels_brain.kscene.graph" / "brain.py"),
                           init_globals={"DRIVE_POLICY": False})
Navigator = reference["FusedNavigator"]
aligned_attitude = reference["aligned_attitude"]
Tracker = runpy.run_path(str(Path(__file__).with_name("moving.py")))["Tracker"]

STEP = .10
HORIZON = 16
SAMPLES = 48
RADIUS = .43
TEMPERATURE = .34


class Stick(NamedTuple):
    throttle: float
    turn: float


STOP = Stick(0., 0.)


def clip(value, limit=1.):
    return max(-limit, min(limit, value))


def perturbations(rng):
    # Include gentle lane changes even when the random batch only has sharp turns.
    for turn in (-.32, -.16, .16, .32):
        yield [(0., turn if i < 5 else -turn if i < 10 else 0.) for i in range(HORIZON)]
    # Correlated noise in time, symmetric both in steering and in speed.
    for _ in range((SAMPLES-4) // 4):
        dv = rng.gauss(0., .30)
        dw = rng.gauss(0., .45)
        noise = []
        for _ in range(HORIZON):
            noise.append((dv, dw))
            dv = .83*dv + rng.gauss(0., .17)
            dw = .83*dw + rng.gauss(0., .25)
        for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            yield [(a*v, b*w) for v, w in noise]


class Planner:
    def __init__(self):
        self.rng = Random(173)
        self.previous = None

    def plan(self, pose, waypoint, hits, narrow, movers=()):
        x0, z0, yaw, speed, rate = pose
        error, distance, final = waypoint
        direction = -1 if distance < 0 else 1
        limit = .38 if narrow else 1.
        axis = yaw + error
        ux, uz = cos(axis), sin(axis)
        # No predicted centre can get farther than this even at the speed limit.
        reach = max(abs(speed), .55)*STEP*HORIZON + .65
        nearby = [(x, z) for x, z in hits if (x-x0)**2 + (z-z0)**2 < reach*reach]
        initial = min(((x-x0)**2 + (z-z0)**2 for x, z in nearby), default=1.)
        hard = min(initial, RADIUS**2) - 1e-8
        neighbours = {}
        # Compare positions at matching times. Grow the clearance as the
        # constant-velocity extrapolation gets less reliable.
        moving = [[(x+vx*i*STEP, z+vz*i*STEP, STEP*vx, STEP*vz, RADIUS+r+.08*(i+1)*STEP)
                   for x,z,vx,vz,r in movers] for i in range(HORIZON)] if movers else None
        # A pure-pursuit reference seeds the first solve and keeps the warm
        # start responsive to sudden changes in A* lookahead.
        nominal = []
        angle = error
        remaining = abs(distance)
        for i in range(HORIZON):
            turn = clip(1.95*angle, .88)
            cruise = min(.50, 1.3*remaining) if final else .43
            drive = min(limit, cruise/.55) * max(0., cos(angle))**5 * (1-.68*abs(turn))
            remaining = max(0., remaining - STEP*.55*drive)
            angle -= STEP*2.04*turn
            nominal.append((drive, turn))
        base = nominal
        if self.previous and direction == self.previous[0]:
            shifted = self.previous[1][1:] + nominal[-1:]
            base = [(min(limit,.55*v+.45*a), .55*w+.45*b)
                    for (v,w), (a,b) in zip(shifted, nominal)]

        def rollout(controls):
            x, z, heading, v, w = pose
            cost = 0.
            points = [(x, z)]
            last_v, last_w = direction*speed/.55, rate/2.04
            for i, (drive, turn) in enumerate(controls):
                # Reduced prediction of the closed-loop axle, with the same
                # reference slew limits as the downstream 60 Hz balance loop.
                v += clip((direction*.55*drive-v)*.38, 1.02*STEP)
                w += clip((2.04*turn-w)*.75, 6.6*STEP)
                mid = heading + .5*STEP*w
                before_x, before_z = x, z
                x += STEP*v*cos(mid)
                z += STEP*v*sin(mid)
                heading += STEP*w
                points.append((x, z))
                # Exact nearest-hit query shared across rollouts. Within a 10 cm
                # cell a competitor can gain at most the cell diagonal on the
                # hit closest to its centre (triangle inequality).
                cell = round(x*10), round(z*10)
                local = neighbours.get(cell)
                if local is None:
                    cx, cz = .1*cell[0], .1*cell[1]
                    distances = [(hypot(ox-cx, oz-cz), ox, oz) for ox, oz in nearby]
                    cutoff = min(distances, default=(0.,))[0] + .142
                    local = neighbours[cell] = [(a,b) for d,a,b in distances if d <= cutoff]
                closest = .65**2
                for ox, oz in local:
                    dx, dz = ox-x, oz-z
                    d2 = dx*dx + dz*dz
                    if d2 < closest:
                        closest = d2
                if closest < hard:
                    return None, points
                if moving:
                    for ox,oz,dx,dz,guard in moving[i]:
                        # Closest approach anywhere along this time interval.
                        rx, rz = before_x-ox, before_z-oz
                        dx, dz = x-before_x-dx, z-before_z-dz
                        u = max(0., min(1., -(rx*dx+rz*dz)/(dx*dx+dz*dz+1e-12)))
                        margin = hypot(rx+u*dx,rz+u*dz)-guard
                        if margin < 0.:
                            return None, points
                        cost += 24.*max(0., .20-margin)**2
                along = direction*((x-x0)*ux + (z-z0)*uz)
                cross = (z-z0)*ux - (x-x0)*uz
                angle = remainder(axis-heading, 2*pi)
                # Track the visible leg. The A* distance refers to the final
                # endpoint and must never be used as the length of a bend.
                target = min(limit*.55, .43 if not final else min(.50, 1.3*max(0.,abs(distance)-along)))
                risk = max(0., .62 - sqrt(closest))
                cost += (2.4*angle*angle + 6.*cross*cross + 22.*risk*risk
                         + 3.*(direction*v-target)**2 + .05*(drive-last_v)**2
                         + .12*(turn-last_w)**2 + .10*turn*turn)
                last_v, last_w = drive, turn
            if final and abs(distance) < 1.:
                cost += 22.*(along-abs(distance))**2 + 2.*v*v
            return cost + 4.*angle*angle + .12*w*w, points

        valid, rejected = [], []
        def consider(controls):
            cost, path = rollout(controls)
            if cost is None:
                rejected.append(path)
            else:
                valid.append((cost, controls, path))

        consider(base)
        consider([STOP]*HORIZON if moving else nominal)
        for noise in perturbations(self.rng):
            consider([(max(0., min(limit, v+dv)), clip(w+dw))
                      for (v,w), (dv,dw) in zip(base, noise)])
        paths = dict(candidates=[p for _,_,p in valid[::3]], rejected=rejected[:8],
                     moving=[[(x+vx*i*STEP, z+vz*i*STEP) for i in range(HORIZON+1)]
                             for x,z,vx,vz,_ in movers[:8]])
        if not valid:
            self.previous = None
            return STOP, paths
        best = min(valid, key=lambda sample: sample[0])
        weights = [exp((best[0]-cost)/TEMPERATURE) for cost, _, _ in valid]
        total = sum(weights)
        controls = [(sum(k*u[i][0] for k,(_,u,_) in zip(weights,valid))/total,
                     sum(k*u[i][1] for k,(_,u,_) in zip(weights,valid))/total)
                    for i in range(HORIZON)]
        # A convex combination of collision-free controls can hit a post.
        cost, selected = rollout(controls)
        if cost is None or cost > best[0]+TEMPERATURE:
            _, controls, selected = best
        self.previous = direction, controls
        drive, turn = controls[0]
        paths["selected"] = [selected]
        return Stick(direction*drive, turn), paths


class Driver:
    def __init__(self):
        self.nav = Navigator(clearance=RADIUS, preferred_clearance=.50, history_s=4, remember=True)
        self.planner = Planner()
        self.tracker = Tracker()
        self.last_pose = None
        self.elapsed = STEP
        self.speed = self.rate = 0.
        self.yaw = None
        self.command = STOP
        self.target = None

    def step(self, x, z, goal, scan, attitude, speed, dt):
        global kinetica_paths
        self.nav.step((x,0.,z),goal,scan,attitude,dt)
        if not globals().get("STATIC_ONLY") and self.nav.scans:
            stamp, hits = self.nav.scans[-1]
            self.tracker.observe(stamp,hits,x,z)
        yaw = self.nav.heading(x,z,attitude)
        if self.yaw is not None:
            self.rate += dt/(.065+dt)*(clip(remainder(yaw-self.yaw, 2*pi)/dt, 2.5)-self.rate)
        self.yaw = yaw
        self.speed += dt/(.12+dt)*(speed-self.speed)
        self.elapsed += dt
        waypoint = self.nav.waypoint
        if self.target != goal or not waypoint:
            self.target = goal
            self.elapsed = STEP
            self.planner.previous = None
            self.command = STOP
            kinetica_paths = None
        if not waypoint:
            return STOP
        if self.elapsed >= STEP-1e-8:
            self.elapsed = 0.
            pose = x, z, yaw, self.speed, self.rate
            hits = ((.1*i,.1*j) for i,j in self.nav.hits)
            movers = tuple(self.tracker.movers(self.nav.age))
            self.command, kinetica_paths = self.planner.plan(pose, waypoint, hits, self.nav.narrow, movers)
        drive, turn = self.command
        if self.nav.narrow:
            drive = clip(drive,.38)
        self.nav.previous_drive = drive*.55
        return Stick(drive,turn)


driver = Driver()


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan,
            attitude: BodyQuaternion, speed_mps: float, yaw_bias: Angle, *, dt: float) -> Stick:
    global driver, kinetica_paths
    if not 0 < dt <= .1 or not all(map(isfinite, (pos_x,pos_z,*goal,*attitude,speed_mps,yaw_bias))):
        driver = Driver()
        kinetica_paths = None
        return STOP
    if driver.last_pose is not None:
        x, z, bias = driver.last_pose
        if hypot(x-pos_x, z-pos_z) > .20 or abs(yaw_bias-bias) > .15:
            driver = Driver()
            kinetica_paths = None
    driver.last_pose = pos_x, pos_z, yaw_bias
    return driver.step(pos_x,pos_z,goal,scan,aligned_attitude(attitude,yaw_bias),speed_mps,dt)
