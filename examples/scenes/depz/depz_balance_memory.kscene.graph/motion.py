"""Metric motion of the wheel axle from successive rectified stereo pairs."""
from math import atan2, cos, hypot, sin
from typing import NamedTuple

import cv2
import numpy as np


class Motion(NamedTuple):
    start: float
    rotation: np.ndarray
    translation: np.ndarray
    inliers: int


def axle_motion(rotation, translation, rear, baseline):
    """Invert PnP (old points in the new eye), including the left-eye lever arm."""
    sign = -1 if rear else 1
    # Camera right/down/forward to chassis forward/up/right.
    axes = np.array(((0., 0., sign), (0., -1., 0.), (sign, 0., 0.)))
    eye = np.array((sign*.217, .480, -sign*baseline*.5))
    turn = axes @ rotation.T @ axes.T
    return turn, eye - turn @ eye - axes @ rotation.T @ translation.reshape(3)


def estimate(old, new, disp, fx, baseline, rear):
    """Track old stereo landmarks in the next left image, rejecting inconsistent flow."""
    h, w = old.shape
    valid = (disp > 16*fx*baseline/4.) & (disp < 16*min(95., fx*baseline/.35))
    corners = cv2.goodFeaturesToTrack(old, 220, .008, 7, mask=valid.astype(np.uint8))
    if corners is None or len(corners) < 12:
        return None
    tracked, ok, _ = cv2.calcOpticalFlowPyrLK(old, new, corners, None, maxLevel=3)
    back, found, _ = cv2.calcOpticalFlowPyrLK(new, old, tracked, None, maxLevel=3)
    keep = (ok & found).ravel().astype(bool) & (np.linalg.norm((back-corners)[:, 0], axis=1) < .8)
    u, v = tracked[:, 0].T
    keep &= (u >= 0) & (u < w) & (v >= 0) & (v < h)
    if keep.sum() < 12:
        return None
    u, v = corners[keep, 0].T
    cx, cy = .5*(w-1), .5*(h-1)
    depth = (16.*fx*baseline)/disp[v.astype(int), u.astype(int)]
    points = np.column_stack(((u-cx)*depth/fx, (v-cy)*depth/fx, depth))
    pixels = tracked[keep, 0].astype(np.float64)
    camera = np.array(((fx, 0., cx), (0., fx, cy), (0., 0., 1.)))
    success, r, t, ids = cv2.solvePnPRansac(points, pixels, camera, None,
                                           reprojectionError=1.6, flags=cv2.SOLVEPNP_EPNP)
    if not success or len(ids) < max(12, .55*len(points)):
        return None
    indices = ids.ravel()
    uv = pixels[indices]
    if np.ptp(uv[:, 0]) < w*.18 or np.ptp(uv[:, 1]) < h*.12:
        return None
    r, t = cv2.solvePnPRefineLM(points[indices], uv, camera, None, r, t)
    if not np.isfinite(t).all() or not np.isfinite(r).all():
        return None
    turn, shift = axle_motion(cv2.Rodrigues(r)[0], t, rear, baseline)
    return turn, shift, len(ids)


class Tracker:
    def __init__(self, rear):
        self.rear = rear
        self.previous = None

    def update(self, stamp, left, disp, fx, baseline):
        sensor, time = stamp
        gray = cv2.cvtColor(left, cv2.COLOR_RGB2GRAY)
        key = sensor, gray.shape, fx, baseline
        previous = self.previous
        self.previous = key, time, gray, disp
        if previous is None or key != previous[0] or not 0. < time-previous[1] <= .25:
            return None
        result = estimate(previous[2], gray, previous[3], fx, baseline, self.rear)
        return Motion(previous[1], *result) if result is not None else None


def innovation(motion, old, new, old_rotation, new_rotation):
    """Compare vision and wheel/IMU increments over the same exposure interval."""
    dx, dy, dz = old_rotation @ motion.translation
    measured = old_rotation @ motion.rotation
    if abs(dy) > .025 or np.linalg.norm(measured[:, 1]-new_rotation[:, 1]) > .035:
        return None

    def yaw(r):
        return atan2(r[2, 0], r[0, 0])

    def wrap(angle):
        return atan2(sin(angle), cos(angle))

    ex, ez = dx-(new[0]-old[0]), dz-(new[1]-old[1])
    error = wrap(yaw(measured)-yaw(new_rotation))
    if hypot(ex, ez) > .045 or abs(error) > .028:
        return None
    return (ex, ez, error), (dx, dz, wrap(yaw(measured)-yaw(old_rotation)))
