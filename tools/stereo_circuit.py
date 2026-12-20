"""Score recorded physics laps offline. The on-board policy cannot read the circuit."""
import argparse
import re
from pathlib import Path

import numpy as np


def wall_pairs(scene):
    """Consecutive left/right walls define a section of the stereo circuits."""
    walls = re.findall(r'entity "Стена \d+"\n[^\n]+\n +shape box .*? position (\S+) \S+ (\S+)',
                       scene.read_text(encoding="utf-8"))
    if len(walls) < 12 or len(walls) % 2:
        raise ValueError("Expected a circuit of paired wall sections")
    return np.asarray(walls, dtype=float).reshape(-1, 2, 2)


def lap_score(centre, samples):
    """Count signed progress, so reversing or spinning does not finish a lap."""
    vectors = np.roll(centre, -1, axis=0) - centre
    lengths = np.linalg.norm(vectors, axis=1)
    if np.any(lengths <= 0):
        raise ValueError("Degenerate circuit section")
    arc = np.r_[0., lengths.cumsum()]
    length = arc[-1]
    previous = None
    progress = contacts = 0
    for sample in samples:
        point = np.array([sample["x"], sample["z"]])
        if not np.isfinite([*point, sample["time"], sample["wall_N"], sample["y"]]).all():
            raise ValueError("Incomplete physics sample")
        if sample["y"] < .5:
            break
        relative = point - centre
        fractions = ((relative * vectors).sum(axis=1) / lengths**2).clip(0, 1)
        residual = relative - fractions[:, None] * vectors
        i = np.argmin((residual**2).sum(axis=1))
        position = arc[i] + fractions[i] * lengths[i]
        if previous is not None:
            progress += (position - previous + length / 2) % length - length / 2
        previous = position
        contacts += int(sample["wall_N"] > 0)
        if progress >= length - 1e-8:
            # A sampled wall hit outweighs any time gain on these short courses.
            return sample["time"], contacts, sample["time"] + 1000 * bool(contacts)
    return None, contacts, float("inf")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("logs", nargs="+", type=Path)
    args = parser.parse_args()
    centre = wall_pairs(args.scene).mean(axis=1)
    for path in args.logs:
        data = np.genfromtxt(path, delimiter=",", names=True, ndmin=1)
        elapsed, contacts, score = lap_score(centre, data)
        result = "DNF" if elapsed is None else f"{elapsed:.2f} s"
        print(f"{path.name}   {result}   contact samples {contacts}   score {score:.2f}")
