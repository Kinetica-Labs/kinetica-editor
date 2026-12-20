"""Project rectified stereo into a level ROS axle frame. No renderer depth or world pose."""
import math

import cv2
import numpy as np


def matcher():
    return cv2.StereoSGBM_create(0, 48, 5, 200, 800, 1, 63, 3, 0, 1, cv2.STEREO_SGBM_MODE_SGBM_3WAY)


def floor_rays(disparity, camera, pitch):
    """Clear only contiguous patches of stereo-confirmed floor, never empty sky."""
    h, w = disparity.shape
    c, s = math.cos(pitch), math.sin(pitch)
    height = .30 + .217*s + .48*c
    fx, fy, base = camera["fx"], camera["fy"], camera["baseline_m"]
    # The ground plane predicts a vertical disparity gradient. A flat wall
    # at one disparity must not pass just because it crosses the plane.
    row = np.arange(h)
    down = (row-camera["cy"])/fy
    expected = fx*base*(c*down-s)/height
    near = min(h, round(camera["cy"]+fy*math.tan(pitch))+112)
    far = near-80
    if far < 0 or expected[far] < 2.:
        return np.empty((0, 3), dtype="<f4")
    match = np.abs(disparity[far:near]/16.-expected[far:near, None]) < 1.35
    # Starting at the bottom, stop at the first unsupported 8 x 8 patch.
    good = match.reshape(10, 8, w//8, 8).sum(axis=(1, 3)) >= 32
    length = np.logical_and.accumulate(good[::-1], axis=0).sum(axis=0)
    idx = np.flatnonzero(length >= 4)
    v = near-8*length[idx]+4
    depth = fx*base/expected[v]
    forward = c*(depth+.217)-s*(.48-down[v]*depth)
    left = base*.5+(camera["cx"]-(8*idx+3.5))*depth/fx
    scale = np.minimum(1., 3.55/np.hypot(forward, left))
    return np.column_stack((forward*scale, left*scale, np.zeros_like(depth))).astype("<f4")


def points(disparity, camera, pitch):
    # This corridor has tall walls. Check each return against a robust estimate
    # from the same columns near the level horizon, including when leaning.
    h, w = disparity.shape
    mid = round(camera["cy"]+camera["fy"]*math.tan(pitch))
    if not 32 <= mid <= h-32:
        return np.empty((0, 3), dtype="<f4")
    strip = disparity[mid-32:mid+32].reshape(4, 16, w//8, 8).transpose(2, 0, 1, 3).reshape(w//8, 4, 128)
    ok = (strip > 8) & (strip < 46*16)
    counts = ok.sum(axis=2)
    bands = np.take_along_axis(np.sort(np.where(ok, strip, 0), axis=2),
                               -(counts//2+1)[:, :, None], axis=2)[:, :, 0]/16.
    reference = np.median(bands, axis=1)
    supported = ((counts >= 24) & (abs(bands-reference[:, None]) <= 1.25)).sum(axis=1) >= 3
    # Require horizontal support too. Interpolate between adjacent reliable
    # returns only, leaving gaps at depth edges and unmatched columns.
    pair = supported[:-1] & supported[1:] & (abs(np.diff(reference)) < 2.)
    i = np.flatnonzero(pair)
    frac = np.arange(8)/8
    u = (i[:, None]*8+3.5+8*frac).ravel()
    disp = (reference[i, None]*(1-frac)+reference[i+1, None]*frac).ravel()
    depth = camera["fx"]*camera["baseline_m"]/disp
    # The left lens is half a baseline left of the central mount.
    left = camera["baseline_m"]*.5 + (camera["cx"]-u)*depth/camera["fx"]
    up = -math.tan(pitch)*depth
    c, s = math.cos(pitch), math.sin(pitch)
    forward = c*(depth+.217)-s*(up+.48)
    height = .30+s*(depth+.217)+c*(up+.48)
    good = (height > .18) & (height < 1.01) & (forward > .35)
    # Endpoints beyond the marking range still clear previously observed space.
    scale = np.minimum(1., 3.55/np.hypot(forward, left))
    forward *= scale
    left *= scale
    return np.column_stack((forward[good], left[good], height[good])).astype("<f4")


class StereoEvidence:
    """Keep recent corroborated stereo hits separate from the permanent survey."""
    def __init__(self):
        self.previous = set()
        self.time = -1.
        self.last_hit = {}

    def confirm(self, xyz, pose, stamp):
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        xy = xyz[:, :2] @ np.array([[c, s], [-s, c]]) + (pose.x, pose.y)
        cells = list(map(tuple, np.floor(xy/.075).astype(int).tolist()))
        current = set(cells)
        valid = set()
        if 0 < stamp-self.time <= .32:
            for x, y in self.previous:
                valid.update((x+i, y+j) for i in (-1, 0, 1) for j in (-1, 0, 1))
        self.previous, self.time = current, stamp
        return xy[np.fromiter((p in valid for p in cells), dtype=bool)]

    def observe(self, xyz, pose, stamp, info):
        # Ignore distant clearing rays. A single close hit still brakes immediately in the driver.
        nearby = xyz[np.hypot(xyz[:, 0], xyz[:, 1]) <= 2.]
        hits = self.confirm(nearby, pose, stamp)
        origin = info.origin.position
        for j, i in np.floor((hits-(origin.x, origin.y))/info.resolution).astype(int).tolist():
            if 0 <= i < info.height and 0 <= j < info.width:
                self.last_hit[i, j] = stamp

    def overlay(self, costs, now):
        for cell, stamp in list(self.last_hit.items()):
            if now-stamp > 2.5:
                del self.last_hit[cell]
            elif 0 <= costs[cell] < 100:
                costs[cell] = 100


class Odometry:
    """Wheel phase plus chassis pitch gives the absolute rolling angle."""
    def __init__(self, yaw_gain=1.):
        self.yaw_gain = yaw_gain
        self.x = self.y = self.yaw = self.rate = self.time = 0.
        self.previous_yaw = self.phase = None

    def update(self, t, attitude, wheel, pitch):
        w, x, y, z = attitude
        yaw = math.atan2(2*(w*y-x*z), 1-2*(y*y+z*z))
        phase = wheel+pitch
        if self.previous_yaw is None:
            self.previous_yaw, self.phase = yaw, phase
        delta = self.yaw_gain*math.remainder(yaw-self.previous_yaw, math.tau)
        self.previous_yaw = yaw
        distance = -.30*(phase-self.phase)
        self.x += distance*math.cos(self.yaw+delta*.5)
        self.y += distance*math.sin(self.yaw+delta*.5)
        self.yaw += delta
        self.rate = delta/(t-self.time) if t > self.time else 0.
        self.phase, self.time = phase, t
        return math.asin(max(-1., min(1., 2.*(x*y+w*z))))
