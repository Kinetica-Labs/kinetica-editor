"""Pass sensor samples to the private Nav2 runner without waiting on a balance tick."""
import json
import math
import socket
import time
from pathlib import Path
from typing import NamedTuple

StereoCamera = dict
BodyQuaternion = Position = tuple
Angle = AngularSpeed = float
KINETICA_PATHS = True


class Stick(NamedTuple):
    throttle: float
    turn: float


def stick(v, omega):
    # ROS positive yaw turns left. The corridor stick turns right at +1.
    if not math.isfinite(v) or not math.isfinite(omega):
        return Stick(0., 0.)
    return Stick(max(0., min(.65, v))/1.28, max(-1., min(1., -omega/1.08)))


link = None
elapsed = 0.
command = (None, -1., -1.)


def receive(camera, attitude, wheel, pitch, speed_mps, goal, dt):
    global elapsed, command, link, kinetica_paths
    if not 0 < dt <= .1:
        command = (None, -1., -1.)
        elapsed = 0.
        kinetica_paths = None
        return None
    else:
        elapsed += dt
    if link is None:
        path = Path(__file__).with_name("endpoint")
        if not path.exists():
            return None
        link = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        link.bind("")
        link.setblocking(False)
        try:
            link.connect(path.read_text())
        except OSError:
            link.close()
            link = None
            return None
    try:
        link.send(json.dumps([elapsed, camera["sensor"], attitude, wheel, pitch, speed_mps, goal]).encode())
        for _ in range(12):
            stamp, *signals, paths = json.loads(link.recv(16384))
            command = (signals, stamp, time.monotonic())
            kinetica_paths = paths
    except BlockingIOError:
        pass
    except OSError:
        link.close()
        link = None
        command = (None, -1., -1.)
    signals, stamp, received = command
    if not 0 <= elapsed-stamp < .30 or time.monotonic()-received > .4 or abs(pitch) > .65:
        kinetica_paths = None
        return None
    return signals


def exchange(camera, attitude, wheel, pitch, speed_mps, goal, dt):
    signals = receive(camera, attitude, wheel, pitch, speed_mps, goal, dt)
    return stick(*signals) if signals and len(signals) == 2 else Stick(0., 0.)


def compute(camera: StereoCamera, attitude: BodyQuaternion, wheel: Angle, pitch: Angle, speed_mps: float, goal: Position,
            *, dt: float) -> Stick:
    return exchange(camera, attitude, wheel, pitch, speed_mps, goal, dt)
