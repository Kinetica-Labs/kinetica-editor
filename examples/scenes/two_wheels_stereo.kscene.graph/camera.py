"""Read a live rectified stereo pair asynchronously and estimate the corridor opening."""
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
from typing import NamedTuple

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"clients/python"))
from kinetica.client import Client, OperationError  # noqa: E402

Angle = float
BodyQuaternion = tuple
StereoCamera = dict
# Immutable snapshots are exchanged with the acquisition thread. A new generation
# invalidates in-flight pictures after restarting the clock or changing the device.
request = (0, 0, 0., 0.)
latest = (0, 0., 0., -1.)
worker = None


class View(NamedTuple):
    aim: Angle
    quality: float
    age_s: float


def opening(disparity, fx, baseline, sine):
    # Project wall samples into the level axle frame. Image columns increase to the right.
    height, width = disparity.shape
    cosine = math.sqrt(max(.01, 1.-sine*sine))
    mid = round((height-1)*.5 + fx*sine/cosine)
    if width < 64 or mid < 0 or mid >= height:
        return 0., 0.
    strip = disparity[max(0, mid-28):mid+33, :width//8*8]
    if len(strip) < 16:
        return 0., 0.
    cells = strip.reshape(len(strip), -1, 8).transpose(1, 0, 2).reshape(width//8, -1)
    good = (cells > 8) & (cells < 46*16)
    counts = good.sum(axis=1)
    ordered = np.sort(np.where(good, cells, 0), axis=1)
    d = ordered[np.arange(len(counts)), -(counts//2+1)]/16.
    valid = counts >= 24
    confidence = float(valid.mean())
    if confidence < .35:
        return 0., 0.
    columns = np.arange(len(d))*8+3.5
    d = np.interp(columns, columns[valid], d[valid])
    slopes = (columns-(width-1)*.5)/fx
    # A short row of virtual cross-sections avoids steering at a single noisy pixel.
    offsets = []
    for depth in (.60, .68, .76):
        clear = d < fx*baseline/depth
        clear[:6] = False
        edges = np.flatnonzero(np.diff(np.r_[False, clear, False]))
        if len(edges) < 2:
            continue
        starts, ends = edges[::2], edges[1::2]
        i = np.argmax(ends-starts)
        if (ends[i]-starts[i])*8*depth/fx < .45:
            continue
        a, b = starts[i], ends[i]-1
        offset = (slopes[a]+slopes[b])*.5*depth - baseline*.5
        forward = depth/cosine+.217*cosine-.48*sine
        offsets.append(math.atan2(offset, forward))
    if len(offsets) < 2:
        return 0., 0.
    return float(np.median(offsets)), confidence


def capture():
    # Never wait for a render on a balance tick. Only the two pictures and calibration
    # enter perception. Neither the eye's world pose nor rendered truth is used.
    global latest
    cv2.setNumThreads(2)
    matcher = cv2.StereoSGBM_create(0, 48, 5, 200, 800, 1, 63, 3, 0, 1, cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    previous = None
    client = None
    while True:
        start = time.monotonic()
        generation, sensor, requested, sine = request
        try:
            if client is None:
                client = Client(timeout=2.)
                # A worker launched on a custom API port must not drive another editor.
                nodes = client.call("graph_get")["nodes"]
                if not any(n.get("path") == __file__ and n.get("enabled") for n in nodes):
                    client.close()
                    return
            with tempfile.TemporaryDirectory(prefix="kinetica-eye-") as folder:
                frame = client.call("sensor_frame", sensor=sensor, raw=True, truth=False,
                                    file=str(Path(folder)/"stereo"))
                stamp = (generation, frame["time"])
                if stamp != previous:
                    def read(side):
                        rgb = np.fromfile(frame[side], dtype=np.uint8).reshape(frame["height"], frame["width"], 3)
                        return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)

                    disparity = matcher.compute(read("left"), read("right"))
                    aim, quality = opening(disparity, frame["fx"], frame["baseline_m"], sine)
                    latest = generation, aim, quality, requested
                    previous = stamp
        except (OSError, OperationError, ValueError, KeyError, cv2.error):
            latest = generation, 0., 0., -1.
            if client is not None:
                client.close()
                client = None
            time.sleep(.25)
        time.sleep(max(.001, 1./15 - (time.monotonic()-start)))


def compute(attitude: BodyQuaternion, camera: StereoCamera, *, dt: float) -> View:
    global worker, request
    generation, sensor, elapsed, _ = request
    if dt <= 0 or sensor != camera["sensor"]:
        generation += 1
        elapsed = 0.
    else:
        elapsed += dt
    w, x, y, z = attitude
    request = generation, camera["sensor"], elapsed, 2.*(x*y+w*z)
    if worker is None:
        worker = threading.Thread(target=capture, daemon=True)
        worker.start()
    source, aim, quality, stamp = latest
    age = elapsed-stamp
    if source != generation or stamp < 0. or not worker.is_alive() or not 0 <= age <= .30:
        return View(0., 0., 1.)
    return View(aim, quality, age)
