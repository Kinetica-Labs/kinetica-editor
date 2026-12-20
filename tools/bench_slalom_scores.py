"""Time direction scorers on identical scans and check a vectorized replay of the same MLP."""
import json
import math
import os
import runpy
from time import perf_counter_ns

import train_slalom_coverage as bench


def observations(node):
    """Take 64 scans per side pattern and check a fresh replay against the recorded rings."""
    import numpy as np
    for seed in list(bench.TRAIN)[::64]:
        path = bench.course(bench.TRAIN[seed])
        _, lines = bench.rollout(seed, path, None, True)
        frames = []
        for line in lines:
            if '"scan"' not in line:
                continue
            r = json.loads(line)
            dx, dz = r["goal"][0]-r["pos_x"], r["goal"][2]-r["pos_z"]
            distance = math.hypot(dx, dz)
            hits = node["points"](r["scan"]["ranges"], r["attitude"])
            if distance >= .65 and hits:
                frames.append((hits, math.atan2(dz, dx), distance))
        with np.load(bench.OUT/"teacher"/f"{seed}.npz", allow_pickle=False) as data:
            rings = [node["ring_of"](hits, a) for hits, a, _ in frames]
            np.testing.assert_array_equal(np.asarray(rings, np.float32), data["samples"][:, :36])
        if len(frames) < 64:
            raise ValueError(f"Insufficient frames on {seed}")
        for i in np.linspace(0, len(frames)-1, 64, dtype=int):
            yield frames[i]


def main():
    os.environ.update(KE_PHYSICS_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    import numpy as np
    node = runpy.run_path(str(bench.rec.FOLDER/"student.py"))
    _, weights = node["check_network"](json.loads((bench.OUT/"mixed.json").read_bytes()))
    matrices = [(np.asarray(w).T, np.asarray(b)) for w, b in weights]

    def vectorized(hits, bearing, distance, layers):
        # A separate CPU benchmark only. The scene can run without NumPy.
        x = np.asarray(node["candidates"](node["ring_of"](hits, bearing), distance))
        for w, b in layers[:-1]:
            x = np.tanh(x @ w + b)
        w, b = layers[-1]
        return (x @ w + b).ravel()

    scorers = [("grid", bench.rec.target_values, np.asarray(node["VECTORS"])),
               ("mixed", node["direction_scores"], weights),
               ("numpy_replay", vectorized, matrices)]
    frames = list(observations(node))
    results = {name: [] for name, _, _ in scorers}
    # Imports, simulation, common filtering and motor control stay outside the timing interval.
    for i, frame in enumerate(frames[:8]+frames):
        values = {}
        k = i % len(scorers)
        for name, fn, params in scorers[k:]+scorers[:k]:
            start = perf_counter_ns()
            scores = fn(*frame, params)
            elapsed = (perf_counter_ns()-start)*1.e-6
            if len(scores) != 36 or not np.isfinite(scores).all():
                raise ValueError("Invalid direction scores")
            values[name] = scores
            if i >= 8:
                results[name].append(elapsed)
        np.testing.assert_allclose(values["mixed"], values["numpy_replay"], rtol=0, atol=1.e-10)
    summary = {name: dict(count=len(times), median_ms=float(np.median(times)),
                          p95_ms=float(np.percentile(times, 95))) for name, times in results.items()}
    print(json.dumps(summary, indent=2))
    (bench.OUT/"timing.json").write_text(json.dumps(dict(summary=summary, ms=results), indent=2)+"\n")


if __name__ == "__main__":
    main()
