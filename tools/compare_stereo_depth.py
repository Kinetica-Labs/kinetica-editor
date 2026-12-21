"""Measure SGBM against rendered Z at identical poses on the two stereo circuits."""
import argparse
import csv
import math
import runpy
import tempfile
from pathlib import Path

import cv2
import numpy as np
from ke_editor import hidden
from stereo_circuit import wall_pairs

SCENES = Path(__file__).resolve().parents[1] / "examples/scenes"
OLD = SCENES / "two_wheels_stereo_chicane.kscene"
NEW = SCENES / "two_wheels_stereo_sprint.kscene"


def textures_only(target):
    """Keep the original lights, tint, geometry, projector and camera."""
    lines = OLD.read_text(encoding="utf-8").splitlines()
    indices = [i for i, line in enumerate(lines) if line.startswith("  texture ")]
    textures = [s for s in NEW.read_text(encoding="utf-8").splitlines() if s.startswith("  texture ")]
    if len(indices) != len(textures) or any('file ""' not in s for s in textures):
        raise ValueError("Expected matching procedural replacements")
    for i, texture in zip(indices, textures):
        lines[i] = texture
    target.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return target


def capture(editor, folder, matcher):
    frame = editor.sensor_frame(sensor=24, raw=True, truth=True, file=str(folder / "pair"))
    shape = frame["height"], frame["width"]

    def gray(side):
        rgb = np.fromfile(frame[side], np.uint8).reshape(*shape, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)

    disp = matcher.compute(gray("left"), gray("right"))
    truth = np.fromfile(frame["depth"], np.float32).reshape(shape)
    valid = (disp > 8) & (disp < 46 * 16)
    depth = 16. * frame["fx"] * frame["baseline_m"] / np.maximum(disp.astype(float), 1.)
    return truth, valid, depth


def compare(output, count):
    vision = runpy.run_path(str(NEW) + ".graph/vision.py")
    matcher = vision["stereo_matcher"]()
    walls = wall_pairs(OLD)
    np.testing.assert_allclose(wall_pairs(NEW), walls)
    cv2.setNumThreads(2)
    with tempfile.TemporaryDirectory(prefix="ke-z-test-") as tmp, hidden(
            plugins=tmp, env={"XDG_CONFIG_HOME": tmp}) as editor, output.open("w", newline="") as file:
        log = csv.writer(file)
        log.writerow(["scene", "section", "pixels", "valid", "within_10cm", "sum_abs_error_m"])
        reference = {}
        for name, path in [("original", OLD), ("textures", textures_only(Path(tmp)/"textures.kscene")),
                           ("sprint", NEW)]:
            editor.scene_open(file=str(path))
            totals = np.zeros(4)
            for j in np.linspace(0, len(walls), count, endpoint=False, dtype=int):
                x, z = walls[j].mean(0)
                dx, dz = walls[j, 1] - walls[j, 0]
                editor.scene_set(id=2, line="shape", key="position", values=[x, .66, z])
                editor.scene_set(id=2, line="shape", key="rotation",
                                 values=[0., math.degrees(math.atan2(dx, dz)), -4.])
                truth, valid, depth = capture(editor, Path(tmp), matcher)
                if name == "original":
                    reference[j] = truth
                else:
                    np.testing.assert_allclose(truth, reference[j], atol=1e-4)
                region = (truth >= .35) & (truth <= vision["FAR_M"])
                error = np.abs(truth - depth)[region & valid]
                row = [region.sum(), len(error), (error <= .1).sum(), error.sum()]
                log.writerow([name, j, *row])
                totals += row
            file.flush()
            pixels, valid_count, good, absolute = totals
            print(f"{name}: valid {valid_count/pixels:.2%}, within 10 cm of all {good/pixels:.2%}, "
                  f"valid MAE {100*absolute/valid_count:.2f} cm", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--poses", type=int, default=32)
    args = parser.parse_args()
    if not 1 <= args.poses <= len(wall_pairs(OLD)):
        parser.error("Choose one or more distinct track sections")
    compare(args.log, args.poses)
