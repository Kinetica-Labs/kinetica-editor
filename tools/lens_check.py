#!/usr/bin/env python3
"""Is the camera's lens right? A check against OpenCV: the editor's camera (scene word camera, its lens k1 k2 k3 p1 p2 -
src/devices/Lens.h) films a chessboard from many places, OpenCV's own calibration reads the lens back from those frames,
and the two lenses are compared where it matters - how far each moves the picture's pixels. A lens that is drawn and warped
right comes back as it was given, to a fraction of the shift it makes.

    python3 tools/lens_check.py [--port 47817] [--k1 -0.2809 --k2 0.0252 --p1 0.0012 --p2 -0.0001 --k3 0.1634]

The default lens is the one OpenCV's own sample pictures (samples/data/left*.jpg, 640 x 480, fx 532.8) calibrate to. It
starts a hidden editor of build/ (or uses one on --port), builds the board - 10 x 7 squares of 5 cm on a white plate - and a
camera with that lens, and moves the camera over a grid of aims so the board reaches the frame's corners, where a lens bends
most. Needs OpenCV for Python (pip install opencv-python): the editor and its tests do not; only this check does. Its
result for the default lens is in docs/models.md («Линза камеры»)."""
import argparse
import math
import os
import sys
import subprocess
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ke_editor import Editor, binary, reachable  # noqa: E402

COLS, ROWS, SQUARE, AT = 10, 7, 0.05, 1.0  # squares across and down, their side [m], the board's distance [m]


def board(ed):
    """The chessboard in the y-z plane at x = AT, facing the camera at the origin: a white plate and black squares."""
    ops = [{"op": "scene_add", "args": {"shape": "box", "position": [AT + 0.006, 1.0, 0.0], "size": [0.01, ROWS * SQUARE + 0.12, COLS * SQUARE + 0.12], "fixed": True}}]
    for i in range(COLS):
        for j in range(ROWS):
            if (i + j) % 2 == 0:
                ops.append({"op": "scene_add", "args": {"shape": "box", "position": [AT, 1.0 - (ROWS / 2 - j - 0.5) * SQUARE, (i - COLS / 2 + 0.5) * SQUARE],
                                                        "size": [0.002, SQUARE, SQUARE], "fixed": True}})
    ids = [r.get("id") for r in ed.scene_batch(ops=ops)["results"]]
    ed.scene_set(id=ids[0], line="shape", key="color", values=[0.95, 0.95, 0.95])
    for i in ids[1:]:
        ed.scene_set(id=i, line="shape", key="color", values=[0.03, 0.03, 0.03])


def film(ed, folder, lens, fx, cx, cy):
    """A camera of the lens on a small block; the block aimed over a grid of yaws and pitches with some roll and distance."""
    host = ed.scene_add(shape="box", position=[0, 1.0, 0], size=[0.04, 0.04, 0.04], fixed=True)["id"]
    cam = ed.assembly_sensor(target=host, kind="camera", face="+x")["id"]
    words = {"width": 640, "height": 480, "fov": 2 * math.degrees(math.atan(320 / fx)), "cx": cx, "cy": cy, "noise": 0}
    words.update(zip(("k1", "k2", "p1", "p2", "k3"), lens))
    for key, value in words.items():
        ed.scene_set(id=cam, line="camera", key=key, values=[value])
    n = 0
    for yaw in (-20, -10, 0, 10, 20):
        for pitch in (-14, 0, 14):
            roll, back = 8 * math.sin(n), 0.15 + 0.1 * math.cos(1.7 * n)
            ed.scene_set(id=host, line="shape", key="position", values=[back, 1.0, 0.0])
            ed.scene_set(id=host, line="shape", key="rotation", values=[roll, yaw, pitch])  # the file's Euler order: Ry Rx Rz
            ed.sensor_frame(sensor=cam, file=os.path.join(folder, f"v{n:02d}"), samples=3)
            n += 1
    ed.scene_delete(ids=[host])
    return n


def calibrate(cv2, np, folder):
    obj = np.zeros((9 * 6, 3), np.float32)
    obj[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2) * SQUARE
    pts3, pts2, size = [], [], None
    for name in sorted(f for f in os.listdir(folder) if f.endswith("_left.png")):
        grey = cv2.imread(os.path.join(folder, name), cv2.IMREAD_GRAYSCALE)
        size = grey.shape[::-1]
        found, corners = cv2.findChessboardCorners(grey, (9, 6))
        if found:
            corners = cv2.cornerSubPix(grey, corners, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
            pts3.append(obj), pts2.append(corners)
    rms, K, d, _, _ = cv2.calibrateCamera(pts3, pts2, size, None, None)
    return len(pts2), rms, K, d.ravel()[:5]


def shift(cv2, np, K_set, d_set, K_got, d_got):
    """Over a grid of the frame's pixels: where each looks by either lens, both put back through the set lens - pixels apart."""
    u, v = np.meshgrid(np.linspace(0, 639, 33), np.linspace(0, 479, 25))
    px = np.stack([u.ravel(), v.ravel()], 1).astype(np.float64).reshape(-1, 1, 2)
    rays = lambda r: np.concatenate([r.reshape(-1, 2), np.ones((r.shape[0], 1))], 1)  # noqa: E731
    a, _ = cv2.projectPoints(rays(cv2.undistortPoints(px, K_set, d_set)), np.zeros(3), np.zeros(3), K_set, d_set)
    b, _ = cv2.projectPoints(rays(cv2.undistortPoints(px, K_got, d_got)), np.zeros(3), np.zeros(3), K_set, d_set)
    lens, _ = cv2.projectPoints(rays(cv2.undistortPoints(px, K_set, d_set)), np.zeros(3), np.zeros(3), K_set, np.zeros(5))
    return np.linalg.norm((a - b).reshape(-1, 2), axis=1), np.linalg.norm((lens - px).reshape(-1, 2), axis=1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=0, help="an editor already running (0: start a hidden one)")
    for name, value in (("k1", -0.2809), ("k2", 0.0252), ("p1", 0.0012), ("p2", -0.0001), ("k3", 0.1634)):
        p.add_argument("--" + name, type=float, default=value)
    p.add_argument("--fx", type=float, default=532.83)
    p.add_argument("--cx", type=float, default=342.49)
    p.add_argument("--cy", type=float, default=233.86)
    a = p.parse_args()
    try:
        import cv2
        import numpy as np
    except ImportError:
        print("this check needs OpenCV for Python: pip install opencv-python")
        return 2
    lens = (a.k1, a.k2, a.p1, a.p2, a.k3)
    process = None
    if a.port == 0:  # a hidden window of its own (--agent-eval: shows nothing), closed at the end
        a.port = 47819
        process = subprocess.Popen([binary(), "--agent-eval", "--api", str(a.port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(240):
            if reachable(a.port):
                break
            time.sleep(0.25)
    ed = Editor(port=a.port)
    try:
        ed.scene_new()
        board(ed)
        with tempfile.TemporaryDirectory() as folder:
            shots = film(ed, folder, lens, a.fx, a.cx, a.cy)
            found, rms, K, d = calibrate(cv2, np, folder)
    finally:
        if process:
            ed.call("app_quit")
    K_set = np.array([[a.fx, 0, a.cx], [0, a.fx, a.cy], [0, 0, 1]])
    apart, moved = shift(cv2, np, K_set, np.array(lens), K, d)
    print(f"board found on {found} of {shots} frames, OpenCV's reprojection error {rms:.3f} px")
    print("lens set      k1 k2 p1 p2 k3 =", " ".join(f"{x:+.4f}" for x in lens), f" fx {a.fx:.1f} cx {a.cx:.1f} cy {a.cy:.1f}")
    print("lens read back                =", " ".join(f"{x:+.4f}" for x in d), f" fx {K[0, 0]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}")
    print(f"the lens moves pixels: median {np.median(moved):.1f}, corner {moved.max():.1f} px; the two lenses apart: median "
          f"{np.median(apart):.2f}, max {apart.max():.2f} px ({100 * apart.max() / max(moved.max(), 1e-9):.1f} % of the corner's shift)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
