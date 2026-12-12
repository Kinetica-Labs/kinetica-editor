#!/usr/bin/env python3
"""Is the camera's lens right? A check against OpenCV: the editor's camera (scene word camera, its lens - scene word distortion,
OpenCV's D, src/devices/Lens.h) films a chessboard from many places, OpenCV's own calibration reads the lens back from those frames,
and the two lenses are compared where it matters - how far each moves the picture's pixels. A lens that is drawn and warped
right comes back as it was given, to a fraction of the shift it makes.

    python3 tools/lens_check.py [--port 47817] [--distortion -0.2809 0.0252 0.0012 -0.0001 0.1634]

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

COLS, ROWS, SQUARE = 10, 7, 0.05  # squares across and down, their side [m]


def board(ed, AT):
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


def film(ed, folder, lens, fx, cx, cy, width, height, spread, rectify=None):
    """A camera of the lens on a small block; the block aimed over a grid of yaws and pitches with some roll and distance."""
    host = ed.scene_add(shape="box", position=[0, 1.0, 0], size=[0.04, 0.04, 0.04], fixed=True)["id"]
    cam = ed.assembly_sensor(target=host, kind="camera", face="+x")["id"]
    words = {"width": [width], "height": [height], "fov": [2 * math.degrees(math.atan(width / 2 / fx))], "cx": [cx], "cy": [cy], "noise": [0], "distortion": list(lens)}
    if rectify is not None:
        words["rectify"] = [rectify]
    for key, values in words.items():
        ed.scene_set(id=cam, line="camera", key=key, values=values)
    n = 0
    for yaw in (-spread[0], -spread[0] / 2, 0, spread[0] / 2, spread[0]):  # the board's centre about a third of the field off the axis
        for pitch in (-spread[1], 0, spread[1]):
            roll, back = 8 * math.sin(n), 0.15 + 0.1 * math.cos(1.7 * n)
            ed.scene_set(id=host, line="shape", key="position", values=[back, 1.0, 0.0])
            ed.scene_set(id=host, line="shape", key="rotation", values=[roll, yaw, pitch])  # the file's Euler order: Ry Rx Rz
            ed.sensor_frame(sensor=cam, file=os.path.join(folder, f"v{n:02d}"), samples=3)
            n += 1
    ed.scene_delete(ids=[host])
    return n


def direct(cv2, np, folder, at, K, D, rectified=False):
    """The plain test, no fitting: the board's inner corners are known in the world and each frame's camera pose is in its
    _camera.json (left_position, left_rotation: x the optical axis, y to the left, z up); OpenCV's own projectPoints puts the
    corners through K and the lens, and each is compared with the corner found on the editor's frame - pixels apart."""
    import json
    corners = np.array([[at - 0.001, 1.0 - (ROWS / 2 - j) * SQUARE, (i - COLS / 2) * SQUARE] for j in range(1, ROWS) for i in range(1, COLS)])
    errors = []
    for name in sorted(f for f in os.listdir(folder) if f.endswith("_left.png")):
        picture = name.replace("_left.png", "_rect.png") if rectified else name  # the straight picture: an ideal camera of its own K
        grey = cv2.imread(os.path.join(folder, picture), cv2.IMREAD_GRAYSCALE)
        found, seen = cv2.findChessboardCorners(grey, (9, 6))
        if not found:
            continue
        seen = cv2.cornerSubPix(grey, seen, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)).reshape(-1, 2)
        with open(os.path.join(folder, name.replace("_left.png", "_camera.json")), encoding="utf-8") as f:
            cam = json.load(f)
        if rectified:
            r = cam["rectified"]
            K, D = np.array([[r["fx"], 0, r["cx"]], [0, r["fy"], r["cy"]], [0, 0, 1]]), [0.0] * 5
        w, x, y, z = cam["left_rotation"]
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])  # columns: the camera's x, y, z in the world
        world_to_cv = np.stack([-R[:, 1], -R[:, 2], R[:, 0]])  # OpenCV's camera: x right, y down, z out of the lens
        t = -world_to_cv @ np.array(cam["left_position"])
        projected, _ = cv2.projectPoints(corners, cv2.Rodrigues(world_to_cv)[0], t, K, np.array(D))
        projected = projected.reshape(-1, 2)
        errors += [np.min(np.linalg.norm(seen - p, axis=1)) for p in projected]  # the nearest found corner: their order may be reversed
    return np.array(errors)


def calibrate(cv2, np, folder, rational=False):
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
    rms, K, d, _, _ = cv2.calibrateCamera(pts3, pts2, size, None, None, flags=cv2.CALIB_RATIONAL_MODEL if rational else 0)
    return len(pts2), rms, K, d.ravel()[:8 if rational else 5]


def apart(np, lens_set, lens_got, fx, cx, cy, width, height):
    """The lens alone, at the set focal length: over a grid of the frame, where each lens puts the same ideal point - pixels
    apart, and how far the set lens itself moves it. (The focal length and the centre OpenCV reads back trade against the
    lens a little; they are not the lens.)"""
    def bend(D, x, y):
        D = list(D) + [0.0] * (8 - len(D))
        k1, k2, p1, p2, k3, k4, k5, k6 = D
        r2 = x * x + y * y
        f = (1 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1 + r2 * (k4 + r2 * (k5 + r2 * k6)))
        return x * f + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * f + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    u, v = np.meshgrid(np.linspace(0, width - 1, 65), np.linspace(0, height - 1, 49))
    x, y = (u - cx) / fx, (v - cy) / fx
    a, b = np.array(bend(lens_set, x, y)), np.array(bend(lens_got, x, y))
    return np.hypot(*(a - b)).ravel() * fx, np.hypot(a[0] - x, a[1] - y).ravel() * fx


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=0, help="an editor already running (0: start a hidden one)")
    p.add_argument("--distortion", type=float, nargs="+", default=[-0.2809, 0.0252, 0.0012, -0.0001, 0.1634], help="OpenCV's D: 5 or 8 numbers")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--rectify", type=float, default=None, help="also check the picture made straight again, with this crop alpha 0..1")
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
    lens = tuple(a.distortion)
    process = None
    if a.port == 0:  # a hidden window of its own (--agent-eval: shows nothing), closed at the end
        a.port = 47819
        if reachable(a.port):
            print(f"port {a.port} is taken by another editor: close it, or give --port to use it")
            return 2
        process = subprocess.Popen([binary(), "--agent-eval", "--api", str(a.port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(240):
            if reachable(a.port):
                break
            time.sleep(0.25)
    ed = Editor(port=a.port)
    try:
        ed.scene_new()
        half_h, half_v = math.atan(a.width / 2 / a.fx), math.atan(a.height / 2 / a.fx)  # half the field, across and up
        at = (ROWS * SQUARE + 0.12) / (2 * math.tan(half_v) * 0.55)  # the board fills about half the frame's height
        board(ed, at)
        a.at = at
        spread = (0.62 * math.degrees(half_h), 0.55 * math.degrees(half_v))
        with tempfile.TemporaryDirectory() as folder:
            shots = film(ed, folder, lens, a.fx, a.cx, a.cy, a.width, a.height, spread, a.rectify)
            if a.rectify is not None:
                straight = direct(cv2, np, folder, a.at, None, None, rectified=True)
            K_set = np.array([[a.fx, 0, a.cx], [0, a.fx, a.cy], [0, 0, 1]])
            errors = direct(cv2, np, folder, a.at, K_set, lens)
            found, rms, K, d = calibrate(cv2, np, folder, len(lens) == 8)
    finally:
        if process:  # its own window goes, answering or not
            try:
                ed.call("app_quit")
            except (ConnectionError, OSError):
                pass
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
    off, moved = apart(np, lens, d, a.fx, a.cx, a.cy, a.width, a.height)
    print(f"board found on {found} of {shots} frames")
    print(f"DIRECT: the editor's corners against OpenCV's projectPoints through the same lens, {len(errors)} corners: median "
          f"{np.median(errors):.3f} px, 95 % {np.percentile(errors, 95):.3f} px, most {errors.max():.3f} px")
    if a.rectify is not None:
        print(f"RECTIFIED (alpha {a.rectify}): the straight picture's corners against an ideal camera of its own K, {len(straight)} corners: "
              f"median {np.median(straight):.3f} px, 95 % {np.percentile(straight, 95):.3f} px, most {straight.max():.3f} px")
    print(f"calibration (a second look; with 8 numbers it is ill-posed outside the board's reach): reprojection error {rms:.3f} px")
    print("lens set      D =", " ".join(f"{x:+.4f}" for x in lens), f" fx {a.fx:.1f} cx {a.cx:.1f} cy {a.cy:.1f}")
    print("lens read back D =", " ".join(f"{x:+.4f}" for x in d), f" fx {K[0, 0]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}")
    print(f"the lens moves pixels: median {np.median(moved):.1f}, most {moved.max():.1f} px; the lens read back is off by: median "
          f"{np.median(off):.2f}, most {off.max():.2f} px ({100 * off.max() / max(moved.max(), 1e-9):.1f} % of the lens's own shift)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
