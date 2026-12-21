"""Measure obstacle points from rendered RGB pairs outside the balance tick."""
from pathlib import Path
import sys
import tempfile
import threading
import time

import cv2
import numpy as np

MAX_DEPTH = 3.2


def green_box(rgb):
    """Largest coherent green region, including partial obstacle masks."""
    r, g, b = cv2.split(rgb)
    mask = (cv2.subtract(g, r) > 17) & (cv2.subtract(g, b) > 13)
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(contour)
    if w < 8 or h < 6 or cv2.contourArea(contour) < .45*w*h:
        return None
    return x + .5*(w-1), y + .5*(h-1), w, h


def pose_at(history, stamp):
    """Interpolate translation and the shortest quaternion arc at capture time."""
    if not history or stamp < history[0][0] - .002 or stamp > history[-1][0] + .002:
        return None
    for a, b in zip(history, history[1:]):
        if stamp > b[0]:
            continue
        t = max(0., (stamp - a[0]) / (b[0] - a[0]))
        u, v = np.asarray(a[3]), np.asarray(b[3])
        if u @ v < 0:
            v = -v
        q = (1.-t)*u + t*v
        return a[1]+t*(b[1]-a[1]), a[2]+t*(b[2]-a[2]), q/np.linalg.norm(q)
    return history[-1][1:]


def rotation(attitude):
    w, x, y, z = attitude
    return ((1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)),
            (2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)),
            (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))


def project(depth, u, v, fx, cx, cy, baseline, attitude):
    """Left-eye pixels to gravity-aligned metres, relative to the axle on the floor."""
    forward = depth + .217
    up = (cy-v)*depth/fx + .480
    side = (u-cx)*depth/fx - baseline*.5
    x, y, z = (a*forward + b*up + c*side for a, b, c in rotation(attitude))
    return x, y+.30, z


def marker(boxes, fx, baseline, cx, cy, attitude):
    """Triangulate two silhouettes. Known marker edge length is 32 cm."""
    a, b = boxes
    if any(box is None or box[0]-.5*box[2] < 1 or box[0]+.5*box[2] > 2*cx-1 for box in boxes):
        return None
    disparity = a[0]-b[0]
    if disparity < 5 or abs(a[1]-b[1]) > 4 or abs(a[2]-b[2]) > .20*a[2]:
        return None
    depth = fx*baseline/disparity
    if not .24 < a[2]*depth/fx < .54:
        return None
    # The centre is behind the front face. A diagonal silhouette includes two sides.
    x, _, z = project(depth, a[0], a[1], fx, cx, cy, baseline, attitude)
    r = rotation(attitude)
    correction = .16 * max(0., min(1., (.45 - a[2]*depth/fx)/.13))
    return x + correction*r[0][0], z + correction*r[2][0]


def points(disp, fx, baseline, attitude, marker_box=None):
    """Reject floor and isolated depth outliers before building a horizontal map."""
    height, width = disp.shape
    cx, cy = (width-1)*.5, (height-1)*.5
    u = np.arange(2, width, 4, dtype=np.float32)
    v = np.arange(2, height, 4, dtype=np.float32)[:, None]
    d = disp[2::4, 2::4].astype(np.float32)
    valid = (d > 8) & (d < 95*16)
    if valid.mean() < .08:
        return None
    depth = 16.*fx*baseline/np.maximum(d, 1)
    x, y, z = project(depth, u, v, fx, cx, cy, baseline, attitude)
    # Require vertical support in a column. The marker passes above this band.
    keep = valid & (depth < MAX_DEPTH) & (depth > .35) & (y > .20) & (y < .88)
    if marker_box is not None:
        # The translucent green waypoint has no collision shape. Exclude its
        # silhouette, not a free-space disk that would erase walls near the goal.
        mx, my, mw, mh = marker_box
        # Left-eye pixels just left of the marker can be occluded in the right
        # eye. SGBM fills those pixels with a copy of the foreground disparity.
        occluded = (u > mx-mw*.5-96) & (u < mx+mw*.5+6) & (np.abs(v-my) < mh*.5+6)
        keep &= ~occluded
    count = keep.sum(axis=0)
    cols = np.flatnonzero(count >= 5)
    if not len(cols):
        return []
    selected = np.where(keep[:, cols], d[:, cols], -1)
    med = np.sort(selected, axis=0)[-(count[cols]//2+1), np.arange(len(cols))]
    support = np.abs(selected-med) < 22
    rows = np.argmin(np.abs(selected-med), axis=0)
    good = support.sum(axis=0) >= np.maximum(5, count[cols]*.60)
    ii = rows[good], cols[good]
    return list(zip(x[ii].tolist(), z[ii].tolist()))


class Stream:
    def __init__(self):
        self.request = self.latest = self.thread = None

    def read(self, sensor):
        self.request = sensor
        if self.thread is None:
            self.thread = threading.Thread(target=self.capture, daemon=True)
            self.thread.start()
        return self.latest

    def measure(self, stamp, left, right, disparity, fx, baseline):
        return green_box(left), green_box(right)

    def capture(self):
        worker = Path(sys.argv[0]).resolve()
        if worker.name == "node_worker.py":
            sys.path.insert(0, str(worker.parents[1]))
        from kinetica.client import Client, OperationError
        cv2.setNumThreads(2)
        matcher = cv2.StereoSGBM_create(0, 96, 5, 200, 800, 1, 63, 5, 40, 1,
                                         cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        client = previous = None
        with tempfile.TemporaryDirectory(prefix="ke-slalom-") as folder:
            while True:
                started = time.monotonic()
                sensor = self.request
                try:
                    if client is None:
                        client = Client(timeout=2.)
                    frame = client.call("sensor_frame", sensor=sensor, raw=True, truth=False,
                                        file=str(Path(folder)/"pair"))
                    stamp = sensor, frame["time"]
                    if stamp != previous:
                        left, right = (np.fromfile(frame[key], np.uint8).reshape(frame["height"], frame["width"], 3)
                                       for key in ("left", "right"))
                        disparity = matcher.compute(cv2.cvtColor(left, cv2.COLOR_RGB2GRAY),
                                                    cv2.cvtColor(right, cv2.COLOR_RGB2GRAY))
                        fx, baseline = frame["fx"], frame["baseline_m"]
                        measurement = self.measure(stamp, left, right, disparity, fx, baseline)
                        self.latest = sensor, frame["time"], disparity, fx, baseline, measurement
                        previous = stamp
                except (OSError, OperationError, ValueError, KeyError, cv2.error):
                    if client is not None:
                        client.close()
                        client = None
                    time.sleep(.25)
                time.sleep(max(.001, 1./12 - (time.monotonic()-started)))
