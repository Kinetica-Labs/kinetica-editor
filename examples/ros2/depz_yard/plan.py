"""Ask Nav2 Smac for four explicit start-to-goal plans in a private ROS domain."""

import argparse
import json
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import detour
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from yard import CONTAINERS, CRATES, FLEET, HERE, OUT


def configuration(folder, bypass):
    step = 0.05
    x, y = np.meshgrid(
        np.arange(-200, 200) * step + 0.025, np.arange(159, -161, -1) * step + 0.025
    )
    cells = np.full(x.shape, 254, np.uint8)
    cells[(abs(x) > 7.9) | (abs(y) > 5.9)] = 0
    for cx, cz, w, d, _ in (detour.OBSTACLES if bypass else CONTAINERS + CRATES):
        cells[(abs(x - cx) <= w / 2 + 0.08) & (abs(y + cz) <= d / 2 + 0.08)] = 0
    (folder / "yard.pgm").write_bytes(b"P5\n400 320\n255\n" + cells.tobytes())
    survey = folder / "yard.yaml"
    survey.write_text(
        yaml.safe_dump(
            {
                "image": "yard.pgm",
                "resolution": step,
                "origin": [-10.0, -8.0, 0.0],
                "negate": 0,
                "occupied_thresh": 0.65,
                "free_thresh": 0.2,
            }
        )
    )
    base = yaml.safe_load((HERE.parent / "stereo_nav2/nav2.yaml").read_text())
    params = {
        k: base[k] for k in ("planner_server", "lifecycle_manager", "global_costmap")
    }
    for name in ("planner_server", "lifecycle_manager"):
        params[name]["ros__parameters"]["use_sim_time"] = False
    params["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = False
    params["lifecycle_manager"]["ros__parameters"]["node_names"] = [
        "map_server",
        "planner_server",
    ]
    params["map_server"] = {
        "ros__parameters": {"yaml_filename": str(survey), "frame_id": "map"}
    }
    grid = params["global_costmap"]["global_costmap"]["ros__parameters"]
    grid.update(
        use_sim_time=False,
        global_frame="map",
        robot_base_frame="survey_origin",
        rolling_window=False,
        plugins=["static_map", "inflation"],
        robot_radius=0.46,
        static_map={
            "plugin": "nav2_costmap_2d::StaticLayer",
            "map_subscribe_transient_local": True,
        },
    )
    grid["inflation"].update(inflation_radius=1.05, cost_scaling_factor=3.0)
    if bypass:
        if params["planner_server"]["ros__parameters"]["GridBased"]["plugin"] != detour.PLANNER:
            raise ValueError("Expected the Smac 2D plugin")
        grid["robot_radius"] = 0.62
        grid["inflation"].update(inflation_radius=1.24, cost_scaling_factor=3.4)
    path = folder / "params.yaml"
    path.write_text(yaml.safe_dump(params, default_flow_style=None, sort_keys=False))
    return str(path)


def result(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done():
        raise TimeoutError("Nav2 action timeout")
    return future.result()


def plan(node, bypass):
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=18):
        raise RuntimeError("Nav2 planner unavailable")
    plans = {}
    for name, (_, _, _, _, start, goal, _, _) in FLEET.items():
        if bypass:
            if name != "Husky":
                continue
            start = detour.START
            goal = (detour.APPROACH[0], 0, detour.APPROACH[1])
        req = ComputePathToPose.Goal()
        req.planner_id = "GridBased"
        req.use_start = True
        for pose, (x, z) in [(req.start, start), (req.goal, (goal[0], goal[2]))]:
            pose.header.frame_id = "map"
            pose.pose.orientation.w = 1.0
            pose.pose.position.x, pose.pose.position.y = float(x), float(-z)
        for _ in range(30):
            handle = result(node, client.send_goal_async(req))
            if handle.accepted:
                answer = result(node, handle.get_result_async())
                if answer.status != GoalStatus.STATUS_SUCCEEDED and not plans:
                    time.sleep(0.25)
                    continue
                break
            time.sleep(0.25)
        if not handle.accepted:
            raise RuntimeError("Inactive planner")
        points = [
            [p.pose.position.x, -p.pose.position.y] for p in answer.result.path.poses
        ]
        if (
            answer.status != GoalStatus.STATUS_SUCCEEDED
            or len(points) < 2
            or math.dist(points[0], start) > 0.10
            or math.dist(points[-1], goal[::2]) > 0.10
        ):
            raise RuntimeError(
                f"Nav2 failed for {name}: {answer.status}, {len(points)} poses"
            )
        plans[name] = [list(start)] + points + [list(goal[::2])]
        print(
            name,
            len(points),
            "poses",
            round(sum(map(math.dist, points, points[1:])), 2),
            "m",
        )
    return plans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--detour", action="store_true")
    bypass = parser.parse_args().detour
    OUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        params = configuration(folder, bypass)
        os.environ["ROS_LOG_DIR"] = tmp
        rclpy.init()
        node = Node("depz_terminal")
        children = []
        try:
            for pkg, exe in [
                ("tf2_ros", "static_transform_publisher"),
                ("nav2_map_server", "map_server"),
                ("nav2_planner", "planner_server"),
                ("nav2_lifecycle_manager", "lifecycle_manager"),
            ]:
                args = (
                    ["--frame-id", "map", "--child-frame-id", "survey_origin"]
                    if pkg == "tf2_ros"
                    else ["--ros-args", "--params-file", params]
                )
                with (OUT / (exe + ".log")).open("w") as log:
                    children.append(
                        subprocess.Popen(
                            [Path(get_package_prefix(pkg)) / "lib" / pkg / exe, *args],
                            stdout=log,
                            stderr=subprocess.STDOUT,
                        )
                    )
            plans = plan(node, bypass)
            if bypass:
                plans = {"planner": detour.PLANNER, "obstacles": detour.OBSTACLES, "path": plans["Husky"][1:-1]}
            (detour.PLAN if bypass else HERE / "routes.json").write_text(
                json.dumps(plans, separators=(",", ":"), allow_nan=False) + "\n"
            )
        finally:
            for child in reversed(children):
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
            for child in children:
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
