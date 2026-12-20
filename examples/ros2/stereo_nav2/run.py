"""Run real Nav2 servers on a Kinetica stereo pair and evaluate with independent simulator poses."""
import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from array import array
from contextlib import contextmanager
from pathlib import Path

import cv2
import numpy as np
import rclpy
import stereo
import survey_map
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from experience import TravelMemory
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as Plan
from path_control import Route, clear_ahead, stopping_distance
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster

from scene import HERE, ROOT, local, prepare, world

sys.path.insert(0, str(ROOT/"tools"))
from ke_editor import Editor, EditorError, hidden, launch, reachable

TREE = get_package_share_directory("nav2_bt_navigator")+"/behavior_trees/navigate_w_replanning_time.xml"


@contextmanager
def servers(directory, position_only, map_file, brain=False):
    params = HERE/"nav2.yaml"
    nodes = [("nav2_planner", "planner_server"), ("nav2_controller", "controller_server"),
             ("nav2_bt_navigator", "bt_navigator"), ("nav2_lifecycle_manager", "lifecycle_manager")]
    if map_file:
        import yaml
        config = yaml.safe_load(params.read_text())
        survey_map.configure(config, map_file)
        if brain:
            nodes = [node for node in nodes if node[1] in ("planner_server", "lifecycle_manager")]
            config["lifecycle_manager"]["ros__parameters"]["node_names"] = ["map_server", "planner_server"]
            # Publish confirmed, expiring stereo hits on top of the survey. Do not also
            # accumulate the same points indefinitely in Nav2's ray-cleared layer.
            grid = config["global_costmap"]["global_costmap"]["ros__parameters"]
            grid["plugins"].remove("stereo")
        params = directory/"nav2.yaml"
        params.write_text(yaml.safe_dump(config, default_flow_style=None, sort_keys=False))
        nodes.insert(0, ("nav2_map_server", "map_server"))
    processes = []
    try:
        for package, name in nodes:
            executable = Path(get_package_prefix(package))/"lib"/package/name
            args = [str(executable), "--ros-args", "--params-file", str(params),
                    "-r", "cmd_vel:=/kinetica_stereo/cmd_vel"]
            if name == "bt_navigator":
                args.extend(["-p", "default_nav_to_pose_bt_xml:="+TREE,
                             "-p", "default_nav_through_poses_bt_xml:="+str(HERE/"through.xml")])
            if position_only and name == "controller_server":
                args.extend(["-p", "target.yaw_goal_tolerance:=3.142"])
            if position_only and name == "planner_server":
                args.extend(["-p", "GridBased.use_final_approach_orientation:=true"])
            with (directory/(name+".log")).open("w") as log:
                processes.append(subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT))
        yield processes
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in processes:
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()


class Bridge(Node):
    def __init__(self, checkpoint=None):
        super().__init__("kinetica_stereo")
        # Effective yaw gain measured on independent driven segments of this
        # scene's MPU-6050 (seed 60113). Applied to increments before integration.
        self.odom = stereo.Odometry(yaw_gain=.97)
        self.clock = self.create_publisher(Clock, "/clock", 5)
        self.pose_pub = self.create_publisher(Odometry, "/odom", 5)
        self.cloud_pub = self.create_publisher(PointCloud2, "/kinetica_stereo/points", 2)
        self.floor_pub = self.create_publisher(PointCloud2, "/kinetica_stereo/floor", 2)
        self.memory = TravelMemory()
        self.checkpoint = checkpoint
        self.survey = None
        self.evidence = None
        self.outlines = []
        self.first_plan = []
        if checkpoint:
            self.target = checkpoint[:2]
            self.create_subscription(OccupancyGrid, "/map", self.load_map,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.memory_pub = self.create_publisher(
            OccupancyGrid, "/kinetica_stereo/experience",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = TransformBroadcaster(self)
        self.configure_driver()
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.map_update, 1)
        self.plans = self.clouds = self.marks = self.commands = 0
        self.floor_only = 0
        self.map_ready = False
        self.plan = []
        self.last_cmd = self.last_cloud = -1.
        self.epoch = None
        self.v = self.omega = 0.
        self.filtered_rate = 0.
        self.matcher = stereo.matcher()
        self.request = self.result = None
        self.destination = self.candidate = None
        self.changed = 0.

    def configure_driver(self):
        self.action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.create_subscription(Twist, "/kinetica_stereo/cmd_vel", self.control, 1)
        self.create_subscription(Plan, "/plan", self.path, 1)

    def control(self, msg):
        self.v, self.omega = msg.linear.x, msg.angular.z
        self.last_cmd = self.odom.time
        self.commands += 1

    def path(self, msg):
        self.plans += 1
        poses = msg.poses
        self.plan = [world(p.pose.position.x, p.pose.position.y)
                     for p in poses[::max(1, math.ceil(len(poses)/23))]]
        if poses:
            self.plan.append(world(poses[-1].pose.position.x, poses[-1].pose.position.y))
            if not self.first_plan:
                self.first_plan = self.plan

    def load_map(self, msg):
        self.survey = survey_map.SurveyMap(msg, self.memory, self.checkpoint)
        self.outlines = self.survey.outlines(world, .36)
        print("Survey received", self.survey.cells.shape, "occupied", int((self.survey.cells == 100).sum()))

    def map_update(self, msg):
        if self.checkpoint:
            if self.survey is None or (msg.info.height, msg.info.width) != self.survey.cells.shape:
                return
            cells = np.frombuffer(msg.data, np.int8).reshape(self.survey.cells.shape)
            if not np.all(cells[self.survey.cells == 100] == 100):
                return
        self.marks = msg.data.count(100)
        self.map_ready = True
        self.costmap = msg
        self.map_time = self.odom.time

    def update_memory(self, stamp):
        m, o = self.memory, self.odom
        m.observe(o.x, o.y)
        if (self.checkpoint and self.survey is None) or (m.time and o.time-m.time < .5):
            return
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = stamp, "odom"
        costs = m.costs(o.time)
        if self.survey:
            grid.info = self.survey.info
            costs = self.survey.costs(costs)
            if self.evidence is not None:
                self.evidence.overlay(costs, o.time)
        else:
            grid.info.width = grid.info.height = m.size
            grid.info.resolution = m.resolution
            grid.info.origin.position.x = grid.info.origin.position.y = m.origin
            grid.info.origin.orientation.w = 1.
        grid.data = array("b", costs.tobytes())
        self.memory_pub.publish(grid)

    def sample(self, data):
        t, sensor, attitude, wheel, pitch, speed, cube = data
        if cube is not None:
            self.target = local(cube[0], cube[2])
        o = self.odom
        self.speed = float(speed)
        dt = t-o.time
        self.tilt = o.update(t, attitude, wheel, pitch)
        if dt > 0.:
            self.filtered_rate += (1-math.exp(-dt/.05))*(o.rate-self.filtered_rate)
        ts = Time(nanoseconds=round(1e9*t)).to_msg()
        self.clock.publish(Clock(clock=ts))
        trans = TransformStamped()
        trans.header.stamp, trans.header.frame_id, trans.child_frame_id = ts, "odom", "base_link"
        trans.transform.translation.x, trans.transform.translation.y = o.x, o.y
        rot = trans.transform.rotation
        rot.w, rot.z = math.cos(o.yaw/2), math.sin(o.yaw/2)
        self.tf.sendTransform(trans)
        msg = Odometry()
        msg.header, msg.child_frame_id = trans.header, "base_link"
        msg.pose.pose.position.x, msg.pose.pose.position.y = o.x, o.y
        msg.pose.pose.orientation = rot
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = float(speed), o.rate
        self.pose_pub.publish(msg)
        self.update_memory(ts)
        return sensor

    def capture(self, ed, directory, sensor):
        frame = ed.sensor_frame(sensor=sensor, truth=False, raw=True, file=str(directory/"eyes"))

        def read(key):
            rgb = np.fromfile(frame[key], dtype=np.uint8).reshape(frame["height"], frame["width"], 3)
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)

        disparity = self.matcher.compute(read("left"), read("right"))
        xyz = stereo.points(disparity, frame, self.tilt)
        # Code nodes first tick after the simulator has initialized the sensors.
        if self.epoch is None:
            self.epoch = frame["time"]-self.odom.time
        exposure = frame["time"]-self.epoch
        if abs(exposure-self.odom.time) > .15:
            return
        floor = stereo.floor_rays(disparity, frame, self.tilt)
        if len(xyz) < 20:
            if len(floor) < 5 or not np.any(np.abs(floor[:, 1]) < .55):
                return
            self.floor_only += 1
        if self.evidence is not None and self.survey is not None:
            # Unconfirmed near returns can still veto forward motion immediately.
            front = xyz[np.abs(xyz[:, 1]) < .36, 0]
            self.nearest = float(front.min()) if front.size else math.inf
            self.evidence.observe(xyz, self.odom, exposure, self.survey.info)
        self.publish_points(self.cloud_pub, xyz, exposure)
        self.publish_points(self.floor_pub, floor, exposure)
        self.last_cloud = self.odom.time
        self.clouds += 1

    @staticmethod
    def publish_points(publisher, xyz, exposure):
        msg = PointCloud2()
        msg.header.frame_id = "base_link"
        msg.header.stamp = Time(nanoseconds=round(exposure*1e9)).to_msg()
        msg.fields = [PointField(name=c, offset=4*i, datatype=PointField.FLOAT32, count=1)
                      for i, c in enumerate("xyz")]
        msg.height, msg.width = 1, len(xyz)
        msg.point_step, msg.row_step = 12, 12*len(xyz)
        msg.data, msg.is_dense = xyz.tobytes(), True
        publisher.publish(msg)

    def navigate(self, goal):
        t = self.odom.time
        if self.candidate is None or math.dist(goal, self.candidate) > .015:
            self.candidate, self.changed = goal, t
        if self.destination is None or math.dist(self.candidate, self.destination) > .035:
            if (t < 2. or t-self.changed < .3 or not self.map_ready or t-self.last_cloud > .25
                    or not self.action.server_is_ready()
                    or (self.request is not None and not self.request.done())):
                return
            self.destination = goal
            self.memory.new_task()
            self.result = None
            self.plan = []
            self.first_plan = []
            self.last_cmd = -1.
            msg = NavigateToPose.Goal()
            msg.pose.header.frame_id = "odom"
            x, y, yaw = goal
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.w = math.cos(yaw/2)
            msg.pose.pose.orientation.z = math.sin(yaw/2)
            msg.behavior_tree = TREE
            self.request = self.action.send_goal_async(msg)
            print("NavigateToPose", goal, "at", round(t, 2))
        if self.request.done() and self.result is None:
            handle = self.request.result()
            if not handle.accepted:
                raise RuntimeError("Nav2 rejected the goal")
            self.result = handle.get_result_async()
        if self.result and self.result.done():
            return self.result.result().status

    def command(self):
        t = self.odom.time
        stopped = (t-self.last_cloud > .25 or t-self.last_cmd > .25 or self.result is None or self.result.done()
                   or math.dist(self.destination, self.candidate) > .035)
        lines = {"candidates": self.outlines}
        if not stopped and len(self.plan) >= 2:
            lines["selected"] = [self.plan]
        elif self.survey and self.result and self.result.done() and len(self.first_plan) >= 2:
            lines["selected"] = [self.first_plan]
        return [t, 0. if stopped else self.v, 0. if stopped else self.omega, lines]


class RouteBridge(Bridge):
    """Nav2 provides paths only. Graph node 17 is the sole source of stick commands."""
    def configure_driver(self):
        self.action = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.route = self.outcome = None
        self.last_plan = -math.inf
        self.best = math.inf
        self.progress = 0.
        self.evidence = stereo.StereoEvidence()
        self.nearest = math.inf
        self.failed_plans = 0

    def navigate(self, goal):
        o = self.odom
        if self.destination is not None and math.dist(self.destination, goal) > .035:
            # Discard both the old route and any pending reply to its request.
            self.destination = self.candidate = None
            self.route = self.outcome = self.request = self.result = None
            self.plan, self.first_plan = [], []
            self.last_plan, self.best = -math.inf, math.inf
            self.failed_plans = 0
        if self.destination is None:
            if self.candidate is None or math.dist(self.candidate, goal) > .015:
                self.candidate, self.changed = goal, o.time
            if o.time-self.changed < .3 or not self.map_ready:
                return
            self.destination = goal
            self.memory.new_task()
            print("Route target", goal, "at", round(o.time, 2))
        if self.outcome is not None:
            return self.outcome
        distance = math.hypot(self.destination[0]-o.x, self.destination[1]-o.y)
        if distance <= .12:
            self.outcome = GoalStatus.STATUS_SUCCEEDED
            return self.outcome
        if self.route is not None:
            if distance < self.best-.05:
                self.best, self.progress = distance, o.time
            if o.time-self.progress > 10.:
                self.outcome = GoalStatus.STATUS_ABORTED
                return self.outcome
        if self.request is not None and self.request.done() and self.result is None:
            handle = self.request.result()
            if not handle.accepted:
                raise RuntimeError("Nav2 rejected the path request")
            self.result = handle.get_result_async()
        if self.result is not None and self.result.done():
            reply = self.result.result()
            path = reply.result.path
            self.request = self.result = None
            if reply.status != GoalStatus.STATUS_SUCCEEDED or path.header.frame_id != "odom" or len(path.poses) < 2:
                self.plan, self.route = [], None
                self.failed_plans += 1
                if self.failed_plans >= 4:
                    self.outcome = GoalStatus.STATUS_ABORTED
                return self.outcome
            self.failed_plans = 0
            self.route = Route([(p.pose.position.x, p.pose.position.y) for p in path.poses])
            self.path(path)
        if (self.request is None and o.time >= 2. and o.time-self.last_plan >= 1.5
                and self.map_ready and o.time-self.last_cloud <= .25 and self.action.server_is_ready()):
            msg = ComputePathToPose.Goal()
            msg.goal.header.frame_id = "odom"
            msg.goal.pose.position.x, msg.goal.pose.position.y = self.destination[:2]
            msg.goal.pose.orientation.w = 1.
            msg.planner_id = "GridBased"
            self.request = self.action.send_goal_async(msg)
            self.last_plan = o.time

    def command(self):
        o = self.odom
        lines = {"candidates": self.outlines}
        if self.plan:
            lines["selected"] = [self.first_plan if self.outcome is not None else self.plan]
        signals = (0.,)*8
        if (self.route and self.outcome is None and o.time-self.last_cloud <= .25
                and o.time-self.map_time <= .65 and o.time-self.last_plan <= 2.):
            grid = self.costmap
            cells = np.frombuffer(grid.data, np.int8).reshape(grid.info.height, grid.info.width)
            if clear_ahead(cells, grid.info, o, self.speed, pivot=True):
                distance = math.dist(self.target, (o.x, o.y))
                limit = min(.70, max(.18, 1.35*(distance-.08)))
                path = self.route.observe(o.x, o.y, o.yaw)
                if (self.nearest < .36+stopping_distance(self.speed) or abs(path[1]) > .85
                        or not clear_ahead(cells, grid.info, o, self.speed)):
                    limit = 0.
                signals = (*path, self.speed, -self.filtered_rate, limit, 1.)
                self.commands += 1
        return [o.time, *signals, lines]


def trial(ed, link, nav, directory, scratch, processes, args):
    walls = [o["id"] for o in ed.scene_list()["objects"] if o["name"].startswith(("Стена ", "Столб "))]
    touched = set()
    min_height = math.inf
    status = finish = None
    last_report = last_photo = last_check = -1.
    started = last_tick = time.monotonic()
    link.setblocking(False)
    # For scoring only. All arena objects, or the nearby short tunnel segments.
    wall_centres = {w["id"]: w["position"][::2] for w in ed.sim_state(ids=walls)["shapes"]}
    if wall_centres.keys() != set(walls):
        raise RuntimeError("Incomplete set of wall probes")
    with (directory/"trial.jsonl").open("w") as log:
        while rclpy.ok():
            if ((not args.interactive and time.monotonic()-started > 105)
                    or (args.map and not nav.map_ready and time.monotonic()-started > 30)
                    or any(p.poll() is not None for p in processes)):
                raise RuntimeError("Timeout or server exit, inspect "+str(directory))
            for _ in range(6):
                rclpy.spin_once(nav, timeout_sec=0.)
            peer = None
            for _ in range(20):
                try:
                    packet, peer = link.recvfrom(4096)
                except BlockingIOError:
                    break
                sensor = nav.sample(json.loads(packet))
            if not peer:
                if time.monotonic()-last_tick > 1.:
                    if ed.sim_state(ids=[2])["mode"] == "edit":
                        return True
                    last_tick = time.monotonic()
                if nav.odom.time == 0 and time.monotonic()-started > 5:
                    raise RuntimeError(str([n.get("error") for n in ed.graph_get()["nodes"]]))
                time.sleep(.003)
                continue
            last_tick = time.monotonic()
            t = nav.odom.time
            goal = (*nav.target, args.goal[2])
            if t-last_photo >= (.20 if finish is not None and args.interactive else .075):
                nav.capture(ed, scratch, sensor)
                last_photo = t
            status = nav.navigate(goal)
            link.sendto(json.dumps(nav.command()).encode(), peer)
            if status is None:
                finish = None
            elif finish is None:
                finish = t
                if status == GoalStatus.STATUS_ABORTED:
                    nav.memory.discourage(nav.odom.x, nav.odom.y)
                nav.memory.save(directory)
                print("Route pilot result" if args.brain else "Nav2 result", status, "at", t)
            if t-last_check >= (.5 if args.interactive and finish is not None and t-finish > 2. else .09):
                state = ed.sim_state(ids=[2, 3, 4])
                if state["mode"] == "edit":
                    return True
                bodies = state["shapes"]
                ax = [sum(b["position"][i] for b in bodies if b["id"] in (3, 4))*.5 for i in (0, 2)]
                h = next(b["position"][1] for b in bodies if b["id"] == 2)
                nearby = walls if args.arena else [i for i, p in wall_centres.items() if math.dist(ax, p) < 1.4]
                for c in ed.sim_measure(objects=nearby)["channels"]:
                    if c["id"].endswith("/contact force") and c["value"] > 0:
                        touched.add(c["id"].split("/")[0])
                row = {"t": t, "axle": ax, "height": h, "odom": [nav.odom.x, nav.odom.y, nav.odom.yaw],
                           "cloud": nav.clouds, "floor_only": nav.floor_only, "marks": nav.marks,
                           "plans": nav.plans,
                           "predicted": nav.plan, "goal": goal, "status": status}
                if args.brain:
                    nodes = {n["id"]: n for n in ed.graph_get()["nodes"]}
                    for i in (23, 17, 4):
                        if nodes[i].get("error"):
                            raise RuntimeError(nodes[i]["error"])
                    row["signals"] = nodes[23].get("values")
                    row["stick"] = nodes[17].get("values")
                    row["weights"] = nodes[17].get("weight_mode")
                    network = nodes[17].get("network", {})
                    if network.get("layers") and (row["signals"] or {}).get("enabled", 0.) > 0.:
                        row["raw"] = network["layers"][-1]
                else:
                    row["twist"] = [nav.v, nav.omega]
                min_height = min(min_height, h)
                if not args.interactive or finish is None or t-finish < 3.:
                    print(json.dumps(row), file=log, flush=True)
                last_check = t
                if int(t) != last_report and (not args.interactive or finish is None):
                    last_report = int(t)
                    print(f"{t:5.1f} s   odom {nav.odom.x:5.2f} {nav.odom.y:5.2f} {nav.odom.yaw:+.2f}   "
                          f"clouds {nav.clouds} walls {nav.marks} plans {nav.plans} "
                          f"cmd {row.get('stick', row.get('twist'))}")
                if h < .49 or (not args.interactive and (touched or (finish is not None and t-finish > 1.75) or t > 75)):
                    break
                if not args.interactive and t > 12 and (not nav.plans if args.brain else nav.result is None):
                    break
        else:
            return False
    report = {"status": status, "goal": goal, "t": t, "frames": nav.clouds, "plans": nav.plans,
                  "driver": "mlp" if args.brain else "rpp", "observations" if args.brain else "commands": nav.commands,
                  "survey": str(args.map) if args.map else None, "map_ready": nav.map_ready,
                  "floor_only": nav.floor_only, "visited_cells": int(np.count_nonzero(nav.memory.visits)),
                  "sampled_wall_contacts": sorted(touched), "min_height_m": min_height,
                  "error_m": math.dist(ax, world(*goal[:2])), "odom_error_m": math.dist(goal[:2], (nav.odom.x, nav.odom.y))}
    if args.brain:
        report["weights"] = row["weights"]
    print(report)
    (directory/"result.json").write_text(json.dumps(report, indent=2))
    return status == GoalStatus.STATUS_SUCCEEDED and not touched and report["error_m"] < .25


@contextmanager
def editor(scene, empty, args):
    if not args.show:
        ready = ()
        if args.zero_weights:
            (empty/"virtual_stick").symlink_to(ROOT/"plugins/virtual_stick", target_is_directory=True)
            ready = ("virtual_stick",)
        with hidden(plugins=str(empty), ready=ready) as ed:
            ed.scene_open(file=str(scene))
            yield ed
        return
    if not reachable():
        # The GUI and its bundled ROS plugin stay outside the navigation domain.
        domain = os.environ["ROS_DOMAIN_ID"]
        try:
            os.environ["ROS_DOMAIN_ID"] = "0" if domain != "0" else "1"
            launch(scene=str(scene))
        finally:
            os.environ["ROS_DOMAIN_ID"] = domain
    ed = Editor()
    try:
        node = next((n for n in ed.graph_get()["nodes"] if n["id"] == 23), {})
        current = Path(node.get("path", ""))
        if (current.name != "adapter.py" or current.parent.name != "Stereo-Nav2.kscene.graph"
                or current.parents[2] != scene.parent.parent):
            raise RuntimeError("A different scene is open. Use the hidden run to preserve it.")
        if current.parent != Path(str(scene)+".graph"):
            if ed.sim_state(ids=[2])["mode"] != "edit":
                ed.sim_stop()
            ed.scene_open(file=str(scene))
        if args.arena:
            ed.view_look(eye=[2.7, 9.75, -1.65], target=[2.7, .25, -3.75])
        else:
            ed.view_look(eye=[2.75, 6.1, -1.9], target=[2.95, .1, -3.35])
        ed.graph_edit(action="pin", id=23, on=True)
        ed.selection_set(ids=[780] if args.interactive or not args.map else [])
        ed.gizmo_set(tool="move", local=False)
        yield ed
    finally:
        ed.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--arena", action="store_true")
    parser.add_argument("--brain", action="store_true", help="Drive a surveyed path with the learned route pilot")
    parser.add_argument("--zero-weights", action="store_true", help="Disable all pilot weights for a negative control")
    parser.add_argument("--map", nargs="?", type=Path, const=HERE/"maps/arena.yaml",
                        help="Load a surveyed Nav2 map before driving to an inspection point")
    parser.add_argument("--interactive", action="store_true")
    parser.add_argument("--position-only", action="store_true", help="Use the same goal tolerance as the movable cube")
    parser.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "YAW"))
    args = parser.parse_args()
    if args.zero_weights and not args.brain:
        parser.error("--zero-weights requires --brain")
    if args.brain:
        args.map = args.map or HERE/"maps/arena.yaml"
        args.position_only = True
        if args.goal and args.goal[2] != 0.:
            parser.error("--brain drives to a position only. Use --goal X Y 0")
    if args.map:
        args.arena = True
        if not args.map.is_file():
            parser.error(f"Map not found: {args.map}")
        if args.goal is None:
            args.goal = [4., .45, 0.]
            args.position_only = True
    if args.goal is None:
        args.goal = [4., -.65, 0.] if args.arena else [4., .5, 0.]
    if not all(map(math.isfinite, args.goal)):
        parser.error("Goal must be finite")
    args.show |= args.interactive
    directory = ROOT/"outputs/route/tunnel/nav2"
    directory.mkdir(exist_ok=True, parents=True)
    directory = Path(tempfile.mkdtemp(prefix="run-", dir=directory))
    print(directory)
    os.environ["ROS_LOG_DIR"] = str(directory/"ros")
    cv2.setNumThreads(2)
    rclpy.init(args=[])
    nav = RouteBridge(args.goal) if args.brain else Bridge(args.goal if args.map else None)
    try:
        with tempfile.TemporaryDirectory(prefix="ke-stereo-") as folder, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as link:
            endpoint = folder+"/bridge"
            link.bind(endpoint)
            scene = prepare(directory, endpoint, args.goal, args.arena, mapped=bool(args.map), brain=args.brain,
                            interactive=args.interactive)
            empty = Path(folder)/"empty"
            empty.mkdir()
            with editor(scene, empty, args) as ed:
                check = ed.assembly_check()
                if not check["clean"]:
                    raise RuntimeError(check)
                for i in ((22, 23, 17, 4) if args.brain else (22, 23, 4)):
                    ed.graph_edit(action="code_enable", id=i, on=True)
                if args.zero_weights:
                    ed.graph_edit(action="network", id=17, weight_mode="zero")
                elif args.show and args.brain:
                    ed.graph_edit(action="network", id=17, all_links=True, fit=True)
                with servers(directory, args.interactive or args.position_only, args.map, args.brain) as processes:
                    # The ongoing sensor reader is a robot driver. Keep the
                    # normal editor connection for edits and playback controls.
                    reader = Editor(src="plugin:stereo_nav2") if args.show else ed
                    try:
                        ed.sim_play()
                        return trial(reader, link, nav, directory, Path(folder), processes, args)
                    except (ConnectionRefusedError, EditorError):
                        # Stop can close the graph socket between receiving a
                        # sensor sample and replying with its new command.
                        if args.interactive and ed.sim_state(ids=[2])["mode"] == "edit":
                            return True
                        raise
                    finally:
                        nav.memory.save(directory)
                        if reader is not ed:
                            reader.close()
                        if args.show and ed.sim_state(ids=[2])["mode"] == "playing":
                            ed.sim_pause()
                            ed.view_screenshot(file=str(directory/"finish.png"))
                        elif not args.show:
                            ed.sim_stop()
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
