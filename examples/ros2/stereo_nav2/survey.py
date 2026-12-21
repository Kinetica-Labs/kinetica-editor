"""Survey an empty arena once with ceiling stereo pairs. Export a Nav2 map without any robot or goal."""
import argparse
import math
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

from scene import ROOT, A, empty_arena, world

sys.path.insert(0, str(ROOT/"tools"))
from ke_editor import hidden

HEIGHT = 4.6
STATIONS = (.55, 4.85)
ORIGIN = (-2., -2.6)
STEP = .05
SHAPE = (104, 188)


def capture(directory):
    """Only the survey fixture sees the simulated room. No renderer depth, object IDs or poses."""
    scene = directory/"Ceiling.kscene"
    data = empty_arena()
    for i, station in enumerate(STATIONS):
        x, z = world(station, 0.)
        data += (f'sensor "Потолочная стереокамера {i+1}"\n  object id {801+i} visible 1 locked 1\n'
                 f'  pose position {x} {HEIGHT} {z} rotation 0 {-math.degrees(A)} -90 color .15 .67 .89\n'
                 '  stereo width 1280 height 1024 fov 100 baseline 0.20 projector 0 noise 0 seed 0\nend\n')
    scene.write_text(data)
    with tempfile.TemporaryDirectory() as plugins, hidden(plugins=plugins) as ed:
        ed.scene_open(file=str(scene))
        frames = [ed.sensor_frame(sensor=801+i, truth=False, file=str(directory/f"pair{i+1}"))
                  for i in range(len(STATIONS))]
    return frames


def measure(frame):
    eyes = [cv2.imread(frame[key], cv2.IMREAD_GRAYSCALE) for key in ("left", "right")]
    matcher = cv2.StereoSGBM_create(0, 64, 5, 200, 800, 1, 63, 10, 80, 2, cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    return matcher.compute(*eyes).astype(np.float32)/16.


def votes(disparity, frame, station):
    """Project the left eye in surveyed coordinates, x forward, y left. Row zero is south."""
    fb = frame["fx"]*frame["baseline_m"]
    v, u = np.nonzero(disparity > 0)
    depth = fb/disparity[v, u]
    x = station+frame["baseline_m"]*.5+(frame["cx"]-u)*depth/frame["fx"]
    y = (v-frame["cy"])*depth/frame["fy"]
    j = np.floor((x-ORIGIN[0])/STEP).astype(int)
    i = np.floor((y-ORIGIN[1])/STEP).astype(int)
    valid = (i >= 0) & (i < SHAPE[0]) & (j >= 0) & (j < SHAPE[1])

    def count(mask):
        keep = valid & mask
        return np.bincount(i[keep]*SHAPE[1]+j[keep], minlength=np.prod(SHAPE)).reshape(SHAPE)

    height = HEIGHT-depth
    return count((height > .45) & (height < 2.)), count(np.abs(height) < .22)


def classify(scans):
    """Require several returns per 5 cm cell. Empty or occluded pixels cannot clear obstacles."""
    high, floor = np.sum(scans, axis=0)
    cells = np.full(SHAPE, 205, np.uint8)
    cells[floor >= 5] = 254
    cells[high >= 5] = 0
    return cells


def export(directory, cells):
    # PGM files start at the north edge. ROS occupancy grids start at the south edge.
    if not cv2.imwrite(str(directory/"arena.pgm"), cells[::-1]):
        raise OSError("Could not save the map")
    (directory/"arena.yaml").write_text(
        "# Потолочная съёмка. Начало координат на оси колёс при старте.\n"
        f"image: arena.pgm\nmode: trinary\nresolution: {STEP}\n"
        f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    args.directory.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(2)
    frames = capture(args.directory)
    scans = []
    for frame, station in zip(frames, STATIONS):
        scans.append(votes(measure(frame), frame, station))
        cells = classify(scans)
        print(f"{len(scans)}: occupied {(cells == 0).sum()}, free {(cells == 254).sum()}, "
              f"unknown {(cells == 205).sum()}/{cells.size}")
    export(args.directory, cells)


if __name__ == "__main__":
    main()
