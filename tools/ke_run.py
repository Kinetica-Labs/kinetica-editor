#!/usr/bin/env python3
"""One run of a scene in a hidden editor, measured: did a body reach a point, how soon, what it touched on the way - the
check a robot's scene needs after a change (a car, a drone, a walker), one command instead of a script of its own.

    python3 tools/ke_run.py examples/scenes/X.kscene --body Корпус --to 4.4,0.15,-0.8 [--radius 0.35] [--seconds 120]
            [--touch Стена Столб ...] [--plugins DIR --ready arena ros2] [--ros-domain 7] [--step]

--body: a body's name or id; --to: the point, m; --touch: name prefixes of the objects whose contact counts.
Without --step the scene plays at the wall clock's pace (a plugin, ROS 2 or Nav2 keeps its own time) and the body is
looked at twice a second; --step steps in lockstep with the plugins and waits by sim_step's until - as fast as the
machine allows, for a scene whose controllers keep the simulation's time. Prints one JSON line {reached, time, touched,
path}; the exit code is 0 when it reached the point touching nothing."""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ke_editor import hidden  # noqa: E402


def run(ed, scene, body, to, radius=0.35, seconds=120.0, touch=(), step=False):
    """The run itself on an editor already open: {reached, time, touched, path}."""
    ed.scene_open(file=os.path.abspath(scene))
    objects = ed.scene_list()["objects"]
    ids = [o["id"] for o in objects if str(o["id"]) == str(body) or o["name"] == body]
    if not ids:
        raise SystemExit(f"no body «{body}» in {scene}")
    walls = [o["id"] for o in objects if any(o["name"].startswith(p) for p in touch)]
    names = {o["id"]: o["name"] for o in objects}
    touched, path, t = set(), [], 0.0

    def look():
        if walls:
            for c in ed.sim_measure(objects=walls)["channels"]:
                if c["id"].endswith("/contact force") and c["value"] > 0:
                    touched.add(names.get(int(c["id"].split("/")[0]), c["id"]))
        p = ed.sim_state(ids=ids)["shapes"][0]["position"]
        path.append([round(p[0], 2), round(p[2], 2)])
        return math.dist(p, to) < radius

    if step:  # a second at a time, each stopping early at the point: the touches are looked at between them
        reached = False
        while not reached and t < seconds:
            answer = ed.sim_step(frames=60, state=False, until={"body": ids[0], "point": list(to), "radius": radius})
            t, reached = answer["time"], answer["reached"] or look()
    else:
        ed.sim_play()
        while True:
            t = ed.sim_state()["time"]
            reached = look()
            if reached or t > seconds:
                break
            time.sleep(0.5)
        ed.sim_stop()
    return {"reached": bool(reached), "time": round(t, 1), "touched": sorted(touched), "path": path[::10]}


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    a.add_argument("scene")
    a.add_argument("--body", required=True)
    a.add_argument("--to", required=True, type=lambda s: [float(v) for v in s.split(",")])
    a.add_argument("--radius", type=float, default=0.35)
    a.add_argument("--seconds", type=float, default=120.0)
    a.add_argument("--touch", nargs="*", default=[])
    a.add_argument("--plugins")
    a.add_argument("--ready", nargs="*", default=[])
    a.add_argument("--ros-domain")
    a.add_argument("--step", action="store_true")
    args = a.parse_args(argv)
    env = {"ROS_DOMAIN_ID": args.ros_domain} if args.ros_domain else None
    with hidden(plugins=args.plugins, ready=args.ready, env=env) as ed:
        out = run(ed, args.scene, args.body, args.to, args.radius, args.seconds, args.touch, args.step)
    print(json.dumps(out, ensure_ascii=False))
    return 0 if out["reached"] and not out["touched"] else 1


if __name__ == "__main__":
    sys.exit(main())
