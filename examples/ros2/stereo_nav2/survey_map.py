"""Feed a surveyed ROS map to both Nav2 costmaps and limit travel memory to measured floor."""
import math
from pathlib import Path

import cv2
import numpy as np


def configure(config, map_file):
    """Use the surveyed start as the odometry origin for this first localization experiment."""
    config["map_server"] = {"ros__parameters": {"use_sim_time": True, "frame_id": "odom",
                                                    "yaml_filename": str(Path(map_file).resolve())}}
    config["lifecycle_manager"]["ros__parameters"]["node_names"].insert(0, "map_server")
    config["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = False
    # At 0.10 m/s this balancer can stick, then lurch as the wheel target winds up.
    config["controller_server"]["ros__parameters"]["FollowPath"]["min_approach_linear_velocity"] = .17
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    local["plugins"].insert(0, "survey")
    local["survey"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/map",
                           "map_subscribe_transient_local": True}
    # The global layer receives the surveyed grid plus soft travel costs.
    grid = config["global_costmap"]["global_costmap"]["ros__parameters"]
    grid["rolling_window"] = False


class SurveyMap:
    """A fixed, axis-aligned floor plan. Precompute the lookup into the odometry history."""
    def __init__(self, grid, memory, checkpoint):
        info = grid.info
        rot = info.origin.orientation
        if grid.header.frame_id != "odom" or max(abs(rot.x), abs(rot.y), abs(rot.z)) > 1e-6:
            raise ValueError("Expected an axis-aligned map in odom")
        if not math.isclose(info.resolution, memory.resolution, abs_tol=1e-6):
            raise ValueError("Expected a 5 cm map")
        self.info = info
        self.cells = np.array(grid.data, dtype=np.int8).reshape(info.height, info.width)
        self.cells.setflags(write=False)
        if not np.isin(self.cells, [-1, 0, 100]).all():
            raise ValueError("Expected a trinary occupancy grid")
        self.offset = []
        for start, size in [(info.origin.position.x, info.width), (info.origin.position.y, info.height)]:
            offset = round((start-memory.origin)/memory.resolution)
            if not math.isclose(memory.origin + offset*memory.resolution, start, abs_tol=1e-5):
                raise ValueError("Map origin must lie on the 5 cm grid")
            if offset < 0 or offset + size > memory.size:
                raise ValueError("Map exceeds the 24 m travel grid")
            self.offset.append(offset)
        for x, y in [(0., 0.), checkpoint[:2]]:
            j, i = memory.cell(x, y)
            j, i = j-self.offset[0], i-self.offset[1]
            if not (0 <= i < info.height and 0 <= j < info.width and self.cells[i, j] == 0):
                raise ValueError(f"Start/checkpoint {(x, y)} must be on surveyed free floor")

    def costs(self, travel):
        x, y = self.offset
        region = travel[y:y+self.info.height, x:x+self.info.width]
        return np.where(self.cells == 0, region, self.cells)

    def outlines(self, world, radius):
        """Bounded display of robot-radius offsets. Navigation always uses the full grid."""
        occupied = (self.cells == 100).astype(np.uint8)
        distance = cv2.distanceTransform(1-occupied, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        mask = (distance*self.info.resolution <= radius).astype(np.uint8)
        contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        origin = self.info.origin.position
        lines = []
        for contour in sorted(contours, key=cv2.contourArea, reverse=True):
            if cv2.contourArea(contour) < 4:
                continue
            points = cv2.approxPolyDP(contour, .8, True).reshape(-1, 2)
            line = [[round(float(a), 3) for a in world(origin.x+(i+.5)*self.info.resolution,
                                                       origin.y+(j+.5)*self.info.resolution)]
                    for i, j in points]
            line.append(line[0])
            for start in range(0, len(line)-1, 23):
                lines.append(line[start:start+24])
                if len(lines) == 24:
                    return lines
        return lines
