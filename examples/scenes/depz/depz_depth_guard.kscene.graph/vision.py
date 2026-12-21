"""Turn the whole stereo image into pooled depth and support maps for the CNN."""
import os
import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HEIGHT, WIDTH = 256, 512
POOL = 8
FAR_M = 3.5


def stereo_matcher():
    return cv2.StereoSGBM_create(0, 48, 5, 200, 800, 1, 63, 3, 0, 1, cv2.STEREO_SGBM_MODE_SGBM_3WAY)


def read_pair(client, sensor, directory, matcher):
    frame = client.call("sensor_frame", sensor=sensor, raw=True, truth=False,
                        file=str(Path(directory)/"eyes"))
    if (frame["height"], frame["width"]) != (HEIGHT, WIDTH):
        raise ValueError("Expected the 512x256 stereo preset")

    def gray(side):
        rgb = np.fromfile(frame[side], np.uint8).reshape(HEIGHT, WIDTH, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)

    return frame, matcher.compute(gray("left"), gray("right"))


def pool(disparity, fx, baseline):
    """Area-pool every 8x8 tile. An invalid pixel contributes zero to both channels."""
    if disparity.shape != (HEIGHT, WIDTH) or not 0 < fx*baseline < 1000:
        raise ValueError("Invalid stereo calibration or dimensions")
    valid = ((disparity > 8) & (disparity < 46*16)).astype(np.float32)
    z = np.minimum(16.*fx*baseline/np.maximum(disparity.astype(np.float32), 1.), FAR_M)
    image = np.stack((z*(valid/FAR_M), valid), axis=-1)
    pooled = cv2.resize(image, (WIDTH//POOL, HEIGHT//POOL), interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(pooled.transpose(2, 0, 1))


class Stream:
    """Acquire on a dedicated thread. Never block the balance loop on the renderer."""
    def __init__(self, owner, encode, pool_frame=pool):
        self.owner = owner
        self.encode = encode
        self.pool = pool_frame
        self.request = (0, None, 0.)
        self.latest = None
        self.thread = None
        self.drop = float(os.getenv("KE_STEREO_CNN_DROP", "0"))
        if not 0. <= self.drop <= 1.:
            raise ValueError("KE_STEREO_CNN_DROP must be between 0 and 1")
        self.rng = np.random.default_rng(731)

    def observe(self, image):
        if self.drop:
            image = image * (self.rng.random(image.shape[1:]) >= self.drop)
        # Pass poor frames to the interlock as explicit evidence, never as a fresh free path.
        return self.encode(image)

    def read(self, sensor, dt):
        generation, device, elapsed = self.request
        if dt <= 0 or sensor != device:
            generation += 1
            elapsed = 0.
        else:
            elapsed += dt
        self.request = generation, sensor, elapsed
        if self.thread is None:
            self.thread = threading.Thread(target=self.capture, daemon=True)
            self.thread.start()
        frame = self.latest
        if frame is None or frame[0] != generation or not self.thread.is_alive():
            return None
        age = elapsed - frame[1]
        if age >= 0.:
            return frame[2], age
        return None

    def capture(self):
        # Kinetica runs node_worker.py in isolated mode. Resolve the SDK from
        # that worker, so the scene can move independently of the source tree.
        worker = Path(sys.argv[0]).resolve()
        if worker.name == "node_worker.py":
            sys.path.insert(0, str(worker.parents[1]))
        from kinetica.client import Client, OperationError

        cv2.setNumThreads(2)
        matcher = stereo_matcher()
        previous = client = None
        with tempfile.TemporaryDirectory(prefix="ke-stereo-cnn-") as folder:
            while True:
                started = time.monotonic()
                generation, sensor, requested = self.request
                try:
                    if client is None:
                        client = Client(timeout=2.)
                        nodes = client.call("graph_get")["nodes"]
                        if not any(n.get("path") == self.owner and n.get("enabled") for n in nodes):
                            client.close()
                            return
                    frame, disp = read_pair(client, sensor, folder, matcher)
                    stamp = generation, frame["time"]
                    if stamp != previous:
                        image = self.pool(disp, frame["fx"], frame["baseline_m"])
                        result = self.observe(image)
                        self.latest = (generation, requested, result) if result is not None else None
                        previous = stamp
                except (OSError, OperationError, ValueError, KeyError, cv2.error):
                    self.latest = None
                    if client is not None:
                        client.close()
                        client = None
                    time.sleep(.25)
                time.sleep(max(.001, 1./15 - (time.monotonic()-started)))
