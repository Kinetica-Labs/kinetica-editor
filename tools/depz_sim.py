#!/usr/bin/env python3
"""Publish an existing Kinetica stereo sensor as the ROS 2 input of DEPZ source:=sim."""
import argparse
from array import array
from contextlib import closing
import math
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import time

from ke_editor import Editor

# examples/sim_capture.py: golden/answers.yml, canvas_1280x720. Override only this exposure.
PROFILE = dict(width=1280, height=720, focal_px=1410.4902183373483, baseline_m=0.060675847927234176)
EYES = ("left", "right")


def stereo_sensor(editor, requested):
    sensors = editor.scene_list(kind="sensor")["objects"]
    cameras = {}
    for obj in sensors:
        sid = obj["id"]
        if requested is not None and sid != requested:
            continue
        if any(line[0] == "stereo" for line in editor.scene_get(id=sid)["lines"]):
            cameras[sid] = obj["name"]
    if not cameras:
        raise RuntimeError("Стереокамера не найдена. Проверьте сцену и номер датчика --sensor.")
    if len(cameras) > 1:
        raise RuntimeError(f"Выберите одну камеру через --sensor ID из {cameras}")
    return next(iter(cameras))


def stamp_parts(seconds):
    # DEPZ stores relative frame times in whole microseconds. Keep its output stamp exact.
    sec, us = divmod(round(seconds * 1_000_000), 1_000_000)
    return sec, us * 1000


def camera_info(frame, right):
    fx, fy, cx, cy = (float(frame[key]) for key in ("fx", "fy", "cx", "cy"))
    tx = -fx * frame["baseline_m"] if right else 0.0
    return dict(width=frame["width"], height=frame["height"], distortion_model="plumb_bob",
                d=[0.0] * 5, k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                p=[fx, 0.0, cx, tx, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])


def pixels(frame, key):
    depth = key == "depth"
    step = frame["width"] * (4 if depth else 3)
    data = array("B", Path(frame[key]).read_bytes())
    if len(data) != step * frame["height"]:
        raise RuntimeError(f"Неверный размер буфера {key} ({len(data)} байт)")
    return dict(width=frame["width"], height=frame["height"], step=step, data=data,
                encoding="32FC1" if depth else "rgb8", is_bigendian=int(depth and sys.byteorder == "big"))


def capture(editor, sensor, prefix):
    frame = editor.sensor_frame(sensor=sensor, truth=True, raw=True, stereo=PROFILE, file=prefix)
    if ("time" not in frame or "right" not in frame or "depth" not in frame
            or any(not math.isclose(frame[k], v, rel_tol=1e-6) for k, v in PROFILE.items())
            or any(frame["distortion"])):
        raise RuntimeError("Нет калиброванной стереопары DEPZ. Пересоберите и перезапустите редактор.")
    return frame


def stream(editor, sensor, prefix, node, args):
    import rclpy
    from builtin_interfaces.msg import Time
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header

    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    clock = None if args.no_clock else node.create_publisher(Clock, "/clock", qos)
    info = {eye: node.create_publisher(CameraInfo, f"/depz_sim/{eye}/camera_info", qos) for eye in EYES}
    rgb = {eye: node.create_publisher(Image, f"/depz_sim/{eye}/image_raw", qos) for eye in EYES}
    truth = node.create_publisher(Image, "/depz_sim/depth_truth", qos)
    node.get_logger().info(f"Стереокамера #{sensor} → /depz_sim, 1280×720. Запустите симуляцию в Kinetica.")
    last = None
    while rclpy.ok():
        start = time.monotonic()
        if clock and node.count_publishers("/clock") > 1:
            raise RuntimeError("В домене уже есть /clock. Отключите другой источник или укажите --no-clock.")
        frame = capture(editor, sensor, prefix)
        sec, ns = stamp_parts(frame["time"])
        stamp = Time(sec=sec, nanosec=ns)
        headers = {eye: Header(stamp=stamp, frame_id=f"depz_{eye}_optical_frame") for eye in EYES}
        if stamp != last:
            # Read and validate the complete set before publishing either eye.
            images = {eye: Image(header=headers[eye], **pixels(frame, eye)) for eye in EYES}
            z = Image(header=headers["left"], **pixels(frame, "depth"))
            if last and (sec, ns) < (last.sec, last.nanosec):
                node.get_logger().warning("Время сброшено. Перезапустите camera_node для нового заезда.")
        if clock:
            clock.publish(Clock(clock=stamp))
        for eye in EYES:
            info[eye].publish(CameraInfo(header=headers[eye], **camera_info(frame, eye == "right")))
        if stamp != last:
            for eye in EYES:
                rgb[eye].publish(images[eye])
            truth.publish(z)
            last = stamp
        time.sleep(max(0, 1 / args.hz - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor", type=int, help="ID стереокамеры в сцене")
    parser.add_argument("--port", type=int, help="Порт API Kinetica (по умолчанию 47801)")
    parser.add_argument("--hz", type=float, default=10.0, help="Максимальная частота съёмки в Гц")
    parser.add_argument("--no-clock", action="store_true", help="Если /clock уже публикует плагин ROS 2 Kinetica")
    args = parser.parse_args()
    if not math.isfinite(args.hz) or args.hz <= 0:
        parser.error("--hz должен быть положительным")
    try:
        import rclpy
    except ImportError:
        parser.error("Выполните source /opt/ros/humble/setup.bash и используйте /usr/bin/python3")
    shm = Path("/dev/shm")
    root = shm if shm.is_dir() and shutil.disk_usage(shm).free > 16 * 1024**2 else None
    with closing(Editor(port=args.port)) as editor, TemporaryDirectory(prefix="ke-depz-", dir=root) as folder:
        sensor = stereo_sensor(editor, args.sensor)
        rclpy.init(args=[])
        node = rclpy.create_node("kinetica_depz_sim")
        try:
            stream(editor, sensor, str(Path(folder) / "pair"), node, args)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as error:
        sys.exit(str(error))
