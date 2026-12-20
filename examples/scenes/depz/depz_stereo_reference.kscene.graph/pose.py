"""Estimate axle motion in the start frame from front stereo observations alone."""
from collections import deque
from math import atan2, cos, sin
from pathlib import Path
import runpy
from typing import NamedTuple

import cv2
import numpy as np

StereoCamera = dict
Angle = float
scenes = Path(__file__).resolve().parents[1]
vision = runpy.run_path(str(scenes / "depz_balance_stereo.kscene.graph" / "stereo.py"))
motion = runpy.run_path(str(scenes / "depz_balance_memory.kscene.graph" / "motion.py"))


class Pose(NamedTuple):
    x_m: float
    z_m: float
    yaw: Angle
    age_s: float
    clearance_m: float
    inliers: float
    revisits: float


class Estimate:
    def __init__(self):
        self.rotation = np.eye(3)
        self.position = np.zeros(3)
        self.last = self.good = -1.
        self.inliers = 0
        self.clearance = -1.
        self.revisits = 0

    def observe(self, stamp, disparity, fx, baseline, change):
        if stamp <= self.last:
            return
        self.last = stamp
        self.inliers = 0
        if change is None:
            return
        elapsed = stamp - change.start
        if (not 0. < elapsed <= .25 or not np.isfinite(change.rotation).all()
                or not np.isfinite(change.translation).all()
                or change.inliers < 12 or np.trace(change.rotation) < 1. + 2. * cos(.08 + 2.4 * elapsed)
                or np.linalg.norm(change.translation) > .025 + 1.1 * elapsed):
            return
        # The axle rolls forward. Project the displacement on the mid-arc tangent
        # to suppress lateral PnP jitter on the distant floor.
        forward = self.rotation @ (change.rotation[:, 0] + np.array([1., 0., 0.]))
        forward /= np.linalg.norm(forward)
        self.position += forward * change.translation[0]
        self.rotation = self.rotation @ change.rotation
        pitch = atan2(self.rotation[1, 0], np.linalg.norm(self.rotation[[0, 2], 0]))
        points = vision["points"](disparity, fx, baseline, (cos(pitch / 2), 0., 0., sin(pitch / 2)))
        if points is None:
            return
        self.clearance = min((x for x, z in points if x > 0 and abs(z) < .36), default=vision["MAX_DEPTH"])
        self.good = stamp
        self.inliers = change.inliers

    def sample(self, now):
        age = now - self.good if self.good >= 0 else -1.
        return Pose(float(self.position[0]), float(self.position[2]),
                    atan2(self.rotation[2, 0], self.rotation[0, 0]), age,
                    self.clearance, float(self.inliers), float(self.revisits))

    def correct(self, reference_position, reference_rotation, match):
        """Only accept geometric registration against a stored stereo observation."""
        if match is None:
            return
        rotation, translation, inliers = match
        delta = reference_position + reference_rotation @ translation - self.position
        relative = self.rotation.T @ reference_rotation @ rotation
        rv = cv2.Rodrigues(relative)[0]
        if (inliers < 45 or not np.isfinite(delta).all() or not np.isfinite(rv).all()
                or np.linalg.norm(delta) > .30 or np.linalg.norm(rv) > .14
                or abs((reference_rotation @ translation)[1]) > .045):
            return
        self.position += .28 * delta
        self.rotation = self.rotation @ cv2.Rodrigues(.28 * rv)[0]
        self.revisits += 1


class Odometry(vision["Stream"]):
    def __init__(self):
        super().__init__()
        self.previous = None
        self.pose = Estimate()
        self.frames = deque(maxlen=160)
        self.checked = -1.

    def revisit(self, stamp, gray, disparity, fx, baseline):
        # Use the local estimate only to shortlist nearby views. No route, clocked
        # waypoint, mesh or world pose contributes a correction.
        pose = self.pose
        if stamp - self.checked < .20 or pose.inliers < 45:
            return
        self.checked = stamp
        nearest = None
        best = float("inf")
        for frame in self.frames:
            _, xyz, rot, _, _ = frame
            dist = np.linalg.norm((pose.position - xyz)[[0, 2]])
            turn = np.linalg.norm(pose.rotation[:, 0] - rot[:, 0])
            score = dist + .8 * turn
            if dist < .38 and turn < .25 and score < best:
                nearest, best = frame, score
        if nearest is not None and stamp - nearest[0] > 8.:
            _, xyz, rot, old, disp = nearest
            match = motion["estimate"](old, gray, disp, fx, baseline, False)
            pose.correct(xyz, rot, match)
        if best > .25:
            self.frames.append((stamp, pose.position.copy(), pose.rotation.copy(), gray, disparity))

    def measure(self, stamp, left, right, disparity, fx, baseline):
        # Integrate each exposure in capture order, even if the control clock skips one.
        # Recover the faint texture of the floor without changing stereo matching.
        gray = cv2.cvtColor(left, cv2.COLOR_RGB2GRAY)
        contrast = cv2.equalizeHist(gray)
        previous = self.previous
        key = stamp[0], gray.shape, fx, baseline
        if previous and (previous[0] != key or stamp[1] < previous[1]):
            self.frames.clear()
            self.pose = Estimate()
            self.checked = -1.
            previous = None
        self.previous = key, stamp[1], gray, contrast, disparity
        change = None
        if previous and previous[0] == key and 0 < stamp[1] - previous[1] <= .25:
            for old, new in ((previous[3], contrast), (previous[2], gray)):
                result = motion["estimate"](old, new, previous[4], fx, baseline, False)
                if result is not None:
                    change = motion["Motion"](previous[1], *result)
                    break
            if change is None and stamp[1] - previous[1] < .14:
                self.previous = previous
        self.pose.observe(stamp[1], disparity, fx, baseline, change)
        self.revisit(stamp[1], contrast, disparity, fx, baseline)
        return self.pose.sample(stamp[1])


stream = Odometry()


def compute(front: StereoCamera, *, dt: float) -> Pose:
    now = kinetica_time_ns * 1e-9
    if "frame" in front:
        if front["frame"] is not None:
            stream.pose.observe(now, *front["frame"], front.get("motion"))
        return stream.pose.sample(now)
    result = stream.read(front["sensor"])
    if not result or result[0] != front["sensor"] or result[1] > now:
        return Pose(0., 0., 0., -1., -1., 0., 0.)
    _, stamp, _, _, _, pose = result
    return pose._replace(age_s=now - stamp + pose.age_s if pose.age_s >= 0 else -1.)
