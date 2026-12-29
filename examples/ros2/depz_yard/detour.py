"""Map shared by the Nav2 planner, the terminal builder and the independent evaluator."""

import itertools
import json
import math
import re

from yard import CONTAINERS, CRATES, FLEET, HERE, SCENES, stable

SCENE = SCENES / "DEPZ-Detour.kscene"
PLAN = HERE / "detour.json"
START = (-6.6, -2.55)
APPROACH = (-1.55, -2.55)
PARK = FLEET["Husky"][5][::2]
BOX = (-4.1, -2.68, 0.82, 0.82, 0.82)
BOX_ID = 100 + 2 * (len(CONTAINERS) + len(CRATES))
# Extend the west lane to leave room for the loaded carrier to turn and straighten.
WALLS = [*CONTAINERS]
WALLS[2] = (-8.75, *CONTAINERS[2][1:])
OBSTACLES = [*WALLS, *CRATES, BOX]
PLANNER = "nav2_smac_planner/SmacPlanner2D"


def check_assets(scene=SCENE):
    """Fail before playback if a partial checkout would change a mesh collider."""
    paths = set(re.findall(r'"(\.\./models/[^"]+)"', scene.read_text()))
    missing = sorted(path for path in paths if not (scene.parent / path).is_file())
    if missing:
        raise FileNotFoundError("Missing scene assets: " + ", ".join(missing))


def ready_for_lumi(sensors, park, destination):
    """Authorize the second run using only the three receiver readings and setpoints."""
    drone = sensors.get(4032, {})
    air_goal = FLEET["E58"][5]
    return (
        destination is not None
        and stable(sensors.get(1075, {}), park, 0.08, 0.20)
        and stable(drone, air_goal, 0.20, 0.30)
        and abs(drone["position"][1] - air_goal[1]) < 0.20
        and stable(
            sensors.get(2040, {}), (destination[0], 0, destination[1]), 0.20, 0.20
        )
    )


def check_box(ed, obstacles):
    """Refuse to drive the saved bypass after an edit to the blocking crate."""
    if [o["id"] for o in obstacles] != [BOX_ID]:
        raise ValueError("Expected a single tagged Nav2 crate")
    x, z, w, d, h = BOX
    for line, key, expected in (
        ("shape", "position", (x, h / 2, z)),
        ("shape", "rotation", (0, 0, 0)),
        ("collider", "size", (w, h, d)),
    ):
        actual = ed.scene_get(id=BOX_ID, line=line, key=key, count=3)["values"]
        if not math.dist(actual, expected) < 0.001:
            raise ValueError("Crate no longer matches the saved Nav2 map")


def distance_to_box(point):
    """Horizontal distance from the chassis origin to the surveyed crate."""
    x, z, w, d, _ = BOX
    return math.hypot(
        max(abs(point[0] - x) - w / 2, 0), max(abs(point[2] - z) - d / 2, 0)
    )


def route():
    record = json.loads(PLAN.read_text())
    points = record["path"]
    if (
        not points
        or record["planner"] != PLANNER
        or record["obstacles"] != [list(item) for item in OBSTACLES]
        or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in points)
        or any(math.dist(a, b) > 0.15 for a, b in itertools.pairwise(points))
        or math.dist(points[0], START) > 0.10
        or math.dist(points[-1], APPROACH) > 0.10
    ):
        raise ValueError("Stale detour map. Re-run plan.sh --detour")
    return [list(START), *points, list(APPROACH), list(PARK)]


if __name__ == "__main__":
    check_assets()
    route()
