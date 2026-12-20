"""Run the trained Conv1d and GRU layers with the standard Python library."""
from collections import deque
from math import exp, tanh
from operator import mul


def linear(inputs, weights, bias):
    return [b+sum(map(mul, row, inputs)) for row, b in zip(weights, bias)]


def conv(rows, weights, bias):
    # Conv1d cross-correlation: stride two, two zero-padded cells on each end.
    padded = [[0., 0., *row, 0., 0.] for row in rows]
    windows = [[x for row in padded for x in row[i:i+5]] for i in range(0,len(rows[0]),2)]
    out = []
    for kernel, b in zip(weights,bias):
        flat = [w for channel in kernel for w in channel]
        out.append([max(0., b+sum(map(mul,flat,patch))) for patch in windows])
    return out


def sigmoid(x):
    return 1./(1.+exp(-x))


class Encoder:
    def __init__(self, model):
        self.params = model["state"]
        self.history = deque(maxlen=model["history"])
        self.stages = []

    def step(self, rays, motion):
        p = self.params
        first = conv(rays,p["c1.weight"],p["c1.bias"])
        second = conv(first,p["c2.weight"],p["c2.bias"])
        flat = [v for row in second for v in row]
        self.history.append((flat,motion))
        states = []
        hidden = [0.]*32
        for index, (features, delta) in enumerate(self.history):
            # No relative odometry before the oldest scan in the window.
            x = features + (delta if index else [delta[0],0.,0.])
            embedded = list(map(tanh,linear(x,p["project.weight"],p["project.bias"])))
            a = linear(embedded,p["memory.weight_ih_l0"],p["memory.bias_ih_l0"])
            b = linear(hidden,p["memory.weight_hh_l0"],p["memory.bias_hh_l0"])
            for i in range(32):
                r = sigmoid(a[i]+b[i])
                z = sigmoid(a[32+i]+b[32+i])
                candidate = tanh(a[64+i]+r*b[64+i])
                hidden[i] += (1-z)*(candidate-hidden[i])
            states.append(hidden.copy())
        raw = linear(hidden,p["readout.weight"],p["readout.bias"])
        self.stages = [
            ("LiDAR", rays), ("Conv1D · 1", first), ("Conv1D · 2", second),
            ("FC + IMU", [embedded]), ("GRU", states), ("FC", [raw]),
        ]
        return raw[0]/6, raw[1]/4, max(-1.,min(1.,raw[2])), raw[3]/4+.65
