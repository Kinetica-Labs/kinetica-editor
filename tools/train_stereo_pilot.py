"""Distil the stereo corridor steering rule into a tiny network. Run with OPENBLAS_NUM_THREADS=1."""
import argparse
import json
from pathlib import Path

import numpy as np
from sklearn.neural_network import MLPRegressor


def examples(count, seed):
    rng = np.random.default_rng(seed)
    aim = rng.uniform(-1., 1., count)
    rate = rng.uniform(-1.45, 1.45, count)
    age = rng.uniform(0., .30, count)
    speed = rng.uniform(-.15, 1., count)
    # Include more examples near the centre, at normal cruising speed and capture latency.
    n = count // 2
    aim[:n] *= .45
    speed[:n] = rng.uniform(.32, .70, n)
    age[:n] *= .5
    angle = aim-rate*age
    throttle = np.maximum(.36, .66-.58*np.abs(angle))/1.28
    turn = np.clip(2*np.maximum(.42, speed)*np.sin(angle)/(.80*1.08), -1, 1)
    return np.column_stack((aim, rate/1.5, age/.30, speed)), np.column_stack((throttle, turn))


def train(output):
    x, y = examples(18000, 519)
    model = MLPRegressor(hidden_layer_sizes=(12, 8), activation="tanh", solver="lbfgs",
                         max_iter=3500, random_state=48, tol=1e-5)
    model.fit(x, y)
    test, target = examples(5000, 887)
    error = np.abs(model.predict(test).clip(-1., 1.)-target)
    print("Holdout MAE, throttle and turn", error.mean(axis=0), "p95", np.percentile(error, 95, axis=0))
    layers = [[w.T.tolist(), b.tolist()] for w, b in zip(model.coefs_, model.intercepts_)]
    output.write_text(json.dumps({"layers": layers}, allow_nan=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="pilot.json in the stereo scene's graph folder")
    train(parser.parse_args().output)
