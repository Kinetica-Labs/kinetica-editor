"""Single lidar Transformer driver. The grid supplies a waypoint, LQR balances the axle."""
from math import atan2, cos, exp, hypot, isfinite, pi, sin, sqrt, tanh
from pathlib import Path
import hashlib
import json
import random
import runpy
from typing import NamedTuple

Position = BodyQuaternion = tuple
Angle = float
LidarScan = dict
KINETICA_LAYERS = (16, 32, 16, 2)
KINETICA_WEIGHT_TEST = True
ROOT = Path(__file__).resolve().parent
Navigator = runpy.run_path(str(ROOT.parent / "two_wheels_challenge.kscene.graph" / "navigate.py"))["Navigator"]
BEARINGS = [(cos(i*pi/6), sin(i*pi/6)) for i in range(12)]
History = runpy.run_path(str(ROOT / "lidar_history.py"))["LidarHistory"] if "LIDAR_HISTORY" in globals() else None


def load_model(mode):
    # The ablation branches never read the checkpoint, including its validation example.
    if mode == "trained":
        return json.loads((ROOT / "model.json").read_text())
    if mode not in ("random", "zero"):
        raise ValueError("weight_mode")
    rng = random.Random(42)

    def dense(inputs, outputs):
        # Same initialization bounds as nn.Linear, including the biases.
        limit = 1. / sqrt(inputs)
        def draw():
            return rng.uniform(-limit, limit) if mode == "random" else 0.
        return [[[draw() for _ in range(inputs)] for _ in range(outputs)], [draw() for _ in range(outputs)]]

    return dict(embed=dense(9, 8), qkv=dense(8, 24), projection=dense(8, 8),
                expand=dense(8, 12), contract=dense(12, 8), readout=dense(8, 1),
                layers=[dense(a, b) for a, b in zip(KINETICA_LAYERS, KINETICA_LAYERS[1:])])


# The offline comparison can substitute the analytic teacher at the same interface.
DRIVE_POLICY = globals().get("DRIVE_POLICY")
if DRIVE_POLICY is None:
    MODEL = load_model(globals().get("KINETICA_WEIGHT_MODE", "trained"))
    KINETICA_WEIGHTS = [w for w, _ in MODEL["layers"]]
    KINETICA_WEIGHT_ID = hashlib.sha256(json.dumps(
        {k: v for k, v in MODEL.items() if k != "check"}, sort_keys=True, separators=(",", ":")
    ).encode()).hexdigest()


class Stick(NamedTuple):
    throttle: float
    turn: float


def dot(a, b):
    return sum(map(float.__mul__, a, b))


def linear(x, layer):
    w, b = layer
    return [dot(row, x)+bias for row, bias in zip(w, b)]


def norm(x):
    mean = sum(x)/len(x)
    scale = 1./sqrt(sum((v-mean)**2 for v in x)/len(x)+1e-5)
    return [(v-mean)*scale for v in x]


def infer(ring, state):
    # Twelve 30-degree tokens, each covering three adjacent 10-degree sectors.
    x = [linear([ring[j-1], ring[j], ring[j+1], *BEARINGS[j//3], *state], MODEL["embed"])
         for j in range(0, 36, 3)]
    projections = [linear(norm(t), MODEL["qkv"]) for t in x]
    keys = [p[8:16] for p in projections]
    values = list(zip(*(p[16:] for p in projections)))
    attention, contexts = [], []
    for token, projected in zip(x, projections):
        logits = [dot(projected[:8], key)/sqrt(8.) for key in keys]
        high = max(logits)
        weights = [exp(v-high) for v in logits]
        total = sum(weights)
        weights = [v/total for v in weights]
        attention.append(weights)
        mix = linear([dot(weights, col) for col in values], MODEL["projection"])
        residual = [a+b for a,b in zip(token, mix)]
        ff = linear([tanh(v) for v in linear(norm(residual), MODEL["expand"])], MODEL["contract"])
        contexts.append(linear([a+b for a,b in zip(residual,ff)], MODEL["readout"])[0])
    layers = [contexts + state]
    for layer in MODEL["layers"]:
        layers.append([tanh(v) for v in linear(layers[-1], layer)])
    return layers, attention


def scan_ring(scan, attitude):
    # Correct the pitched and offset mount. Bearings are relative to the axle.
    w, x, y, z = attitude
    pitch = max(-1., min(1., 2*(x*y+w*z)))
    level = sqrt(1.-pitch*pitch)
    ring = [0.]*36
    ranges = scan["ranges"]
    for i, r in enumerate(ranges):
        if .15 <= r < 4.:
            a = 2*pi*i/len(ranges) - pi
            f, p = (r*cos(a)-.105)*level - .595*pitch, -r*sin(a)
            index = round(atan2(p, f)*18/pi) % 36
            ring[index] = max(ring[index], 1.-hypot(f,p)/4.)
    return ring


def clip(v):
    return max(-1., min(1., v))


def aligned_attitude(q, bias):
    # Apply a world Y rotation. Positive heading turns +X towards +Z.
    w, x, y, z = q
    c, s = cos(bias*.5), sin(bias*.5)
    return c*w+s*y, c*x-s*z, c*y-s*w, c*z+s*x


class FusedNavigator(Navigator):
    def heading(self, x, z, attitude):
        # The localizer already fused the GNSS course. Avoid applying it twice.
        w, i, j, k = attitude
        return atan2(2*(i*k-w*j), 1-2*(j*j+k*k))


class Driver:
    def __init__(self):
        # Wheel sweep around the axle: hypot(0.30, 0.25 + 0.092/2) = 0.4215 m.
        # Reserve 50 cm where possible, slow down in the remaining margin.
        self.nav = FusedNavigator(clearance=.43, preferred_clearance=.50, history_s=4, remember=True)
        self.last_pose = None
        self.speed = 0.
        self.stamp = -1
        self.ring = [0.]*36
        self.history = History(dict(width=LIDAR_HISTORY[0], weights=LIDAR_HISTORY[1],
                                    guard=len(LIDAR_HISTORY)>2 and bool(LIDAR_HISTORY[2]))) if History else None

    def step(self, x, z, goal, scan, attitude, speed, dt):
        global kinetica_frame
        self.nav.step((x,0.,z),goal,scan,attitude,dt)
        waypoint = self.nav.waypoint
        self.speed += dt/(.20+dt)*(speed-self.speed)
        if self.stamp != scan["sample_ns"]:
            self.stamp = scan["sample_ns"]
            self.ring = (self.history.step(scan,attitude,x,z) if self.history else scan_ring(scan,attitude))
        error, distance, final = waypoint or (0.,0.,True)
        state = [clip(error/1.6),clip(distance/.65),clip(self.speed/.55),float(final)]
        if DRIVE_POLICY is None:
            layers, attention = infer(self.ring, state)
            drive, turn = layers[-1]
        else:
            drive, turn = DRIVE_POLICY(self.ring, state)
        # Stop on a missing route or stale scan. Suppress creep and wrong-sign commands.
        if not waypoint or drive*distance <= 0 or abs(error) > 1.35:
            drive = 0.
        if self.nav.narrow:
            drive = max(-.38, min(.38, drive))
        if not waypoint or turn*error <= 0 or abs(error) < .004:
            turn = 0.
        self.nav.previous_drive = drive*.55
        kinetica_frame = None if DRIVE_POLICY is not None else dict(
            layers=layers, attention=attention,
            inputs=[f"{i*30}°" for i in range(12)]+["Δ курса","Дистанция","Скорость","Финиш"],
            outputs=["Ход","Поворот"],
            label=f"Ход {drive:+.2f}   Поворот {turn:+.2f}   Карта {len(self.nav.memory.confirmed)} яч.")
        return Stick(drive, turn)


driver = Driver()


def compute(pos_x: float, pos_z: float, goal: Position, scan: LidarScan,
            attitude: BodyQuaternion, speed_mps: float, yaw_bias: Angle, *, dt: float) -> Stick:
    global driver, kinetica_frame
    if not 0 < dt <= .1 or not all(map(isfinite, (pos_x,pos_z,*goal,*attitude,speed_mps,yaw_bias))):
        driver = Driver()
        kinetica_frame = None
        return Stick(0.,0.)
    if driver.last_pose is not None:
        x, z, bias = driver.last_pose
        if hypot(x-pos_x, z-pos_z) > .20 or abs(yaw_bias-bias) > .15:
            # Do not mix returns projected in incompatible frames.
            driver = Driver()
    driver.last_pose = pos_x, pos_z, yaw_bias
    return driver.step(pos_x,pos_z,goal,scan,aligned_attitude(attitude,yaw_bias),speed_mps,dt)
