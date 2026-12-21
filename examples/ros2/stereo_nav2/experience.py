"""Odometry-only travel memory. Never insert a fake obstacle into the stereo map."""
import math

import cv2
import numpy as np


class TravelMemory:
    # The memory is anchored at the initial odometry origin, independent of the cube.
    resolution = .05
    size = 480
    origin = -.5*resolution*size

    def __init__(self):
        shape = (self.size, self.size)
        self.visits = np.zeros(shape, np.uint16)
        self.last_distance = np.full(shape, -np.inf, np.float32)
        self.heading = np.zeros(shape, np.float32)
        self.penalty = np.zeros(shape, np.float32)
        self.travel = self.time = 0.
        self.last = None
        self.new_task()

    def new_task(self):
        # A deliberate return to a previous destination is not a failed attempt.
        self.leg_start = self.travel
        self.samples = []
        self.last_turn = -math.inf

    def cell(self, x, y):
        return (math.floor((x-self.origin)/self.resolution),
                math.floor((y-self.origin)/self.resolution))

    def discourage(self, x, y):
        # Smooth bounded cost. Even several failed attempts cannot close a passage.
        i, j = self.cell(x, y)
        r = 14
        if r <= min(i, j) and max(i, j) < self.size-r:
            dy, dx = np.ogrid[-r:r+1, -r:r+1]
            patch = self.penalty[j-r:j+r+1, i-r:i+r+1]
            np.minimum(42., patch+28.*np.maximum(0., 1.-(dx*dx+dy*dy)/(r*r))**2, out=patch)

    def observe(self, x, y):
        # Count separate passes, not time spent balancing on the spot.
        point = (x, y)
        heading = 0.
        if self.last is not None:
            delta = math.dist(self.last, point)
            if delta < .05:
                return
            heading = math.atan2(y-self.last[1], x-self.last[0])
            self.travel += delta
        self.last = point
        i, j = self.cell(x, y)
        r = 5
        if r <= min(i, j) and max(i, j) < self.size-r:
            region = np.s_[j-r:j+r+1, i-r:i+r+1]
            dy, dx = np.ogrid[-r:r+1, -r:r+1]
            inside = dx*dx+dy*dy <= r*r
            distance = self.last_distance[region]
            entered = inside & (self.travel-distance > .6)
            # An approach repeated in the same direction during one task is
            # evidence of a loop. Keep reverse travel and future tasks possible.
            repeat = (entered & (distance > self.leg_start) & (self.travel-distance > 1.5)
                      & (np.cos(self.heading[region]-heading) > .7))
            if repeat.sum() >= 3 and self.travel-self.last_turn > 1.4:
                self.discourage(x, y)
                self.last_turn = self.travel
            count = self.visits[region]
            count[entered & (count < 65535)] += 1
            distance[inside] = self.travel
            self.heading[region][inside] = heading

        # Backtracking: after travelling into a branch, the robot has returned
        # almost to a previous position. Penalize the tip, not the way out.
        self.samples.append((self.travel, point))
        while self.travel-self.samples[0][0] > 1.4:
            self.samples.pop(0)
        if self.travel-self.last_turn > 1.4 and self.travel-self.samples[0][0] > 1.1:
            if math.dist(self.samples[0][1], point) < .42:
                self.discourage(*self.samples[len(self.samples)//2][1])
                self.last_turn = self.travel

    def costs(self, t):
        # Keep the history, but halve stale detour costs every 45 simulated seconds.
        self.penalty *= 2.**(-max(0., t-self.time)/45.)
        self.time = t
        familiar = cv2.GaussianBlur((self.visits > 0).astype(np.float32), (13, 13), 3.)
        return np.rint(6.*(1.-familiar)+self.penalty).astype(np.int8)

    def save(self, directory):
        np.savez_compressed(directory/"experience.npz", visits=self.visits, penalty=self.penalty,
                            resolution=self.resolution, origin=self.origin, time=self.time)
