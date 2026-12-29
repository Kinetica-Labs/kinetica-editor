"""Run an isolated Kinetica take and independently measure chassis positions."""

import argparse
import json
import math
import os
import socket
import sys
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

import detour
from director import YardDirector, camera, encoder
from stairs import inspect_dock
from yard import DOG_X, FLEET, OUT, ROOT, SCENE, SCENES

sys.path.insert(0, str(ROOT / "tools"))
from ke_editor import hidden


def run(ed, settings, tmp, events, pipe):
    scene = SCENES / "DEPZ-Stairs.kscene" if settings.stairs else SCENE
    if settings.detour:
        scene = detour.SCENE
    detour.check_assets(scene)
    ed.scene_open(file=str(scene))
    stills = OUT / "Detour" if settings.detour else OUT
    stills.mkdir(exist_ok=True)
    dock = inspect_dock(ed) if settings.stairs else None
    if settings.stairs:
        if not dock:
            raise RuntimeError("No staircase in the scene")
        dock["goal"] = ed.scene_get(id=2043, line="shape", key="position", count=3)[
            "values"
        ]
        surfaces = [o["id"] for o in ed.scene_list(tag="walk_surface")["objects"]]
        rows = ed.scene_bounds(ids=surfaces)["objects"]
        dock["surfaces"] = [r["id"] for r in sorted(rows, key=lambda r: r["min"][0])]
    ed.view_show(signals=False, drawings=False, marks=False)
    ed.view_look(eye=[2.4, 6.1, 9.7], target=[0, 0.25, 0])
    time.sleep(2)
    status = next(p for p in ed.plugin_list()["plugins"] if p["name"] == "depz_yard")
    if status.get("error"):
        raise RuntimeError(status)
    dimensions = ed.scene_bounds(ids=[1063, 1064, 1065, 1066, 1067])["bounds"]["size"]
    print("Chassis mesh and wheels, m", dimensions)
    if abs(dimensions[0] - 0.99) > 0.01 or abs(dimensions[2] - 0.67) > 0.01:
        raise RuntimeError("Check vehicle scale")
    if dock and settings.film:
        before = ed.view_get()
        ed.depz_yard_cinema()
        ed.depz_yard_manual()
        assert ed.view_get()["through"] == before["through"]
    state = ed.sim_step(frames=0, state=True)
    print(state["engine"], len(state["joints"]), flush=True)
    if any(not j["built"] for j in state["joints"]):
        raise RuntimeError("Joint build failure")
    if settings.portrait:
        for i, ticks in enumerate([0, 120]):
            state = ed.sim_step(frames=ticks, state=True)
            dog = next(o["position"] for o in state["shapes"] if o["id"] == 2002)
            belly = ed.sim_contacts(ids=[1080], other=[2002])
            print(dog, belly)
            if i and not (
                belly["touching"]
                and ed.sim_contacts(ids=[1080], other=[4003])["touching"]
            ):
                raise RuntimeError("Both payloads must contact the common deck")
            for label, eye, look in [
                ("side", [-3.32, 0.73, -1.28], [-3.35, 0.48, -2.55]),
                ("wide", [-2.17, 0.95, -1.20], [-3.35, 0.435, -2.55]),
            ]:
                ed.view_look(eye=eye, target=look)
                ed.view_screenshot(
                    file=str(OUT / f"{label}-{i}.png"), clean=True, marks=False
                )
        ed.sim_stop()
        return
    frame = tmp / "frame.png"
    steps = 60 // settings.fps if pipe else 4 if settings.detour else 12
    director = YardDirector() if dock and (pipe or settings.storyboard) else None
    trace = []
    impacts = set()
    crossing = None
    for tick in range(0, settings.seconds * 60 + 1, steps):
        if tick:
            state = ed.sim_step(frames=steps, state=True)
        t = tick / 60
        xyz = {row["id"]: row["position"] for row in state["shapes"]}
        actors = {k: xyz[o + b] for k, (_, o, b, *_) in FLEET.items()}
        stages = (
            [json.loads(row) for row in events.read_text().splitlines()]
            if events.exists()
            else []
        )
        if tick >= 60 and not stages:
            status = next(
                p for p in ed.plugin_list()["plugins"] if p["name"] == "depz_yard"
            )
            raise RuntimeError(f"No terminal controller events after 1 s: {status}")
        current = stages[-1] if stages else {"bypass": settings.detour}
        deck = any({c["a"], c["b"]} == {1080, 4003} for c in state["contacts"])
        belly = any({c["a"], c["b"]} == {1080, 2002} for c in state["contacts"])
        feet = set()
        supports = set()
        rear_on_deck = False
        front_on_landing = False
        for contact in state["contacts"]:
            a, b = sorted((contact["a"], contact["b"]))
            if a == 1080 and b in (2005, 2011, 2017, 2023):
                supports.add(b)
            if a == 1080 and b in (2017, 2023):
                rear_on_deck = True
            if dock and b in dock["surfaces"]:
                if a in (2005, 2011) and b == dock["surfaces"][0]:
                    front_on_landing = True
                if a in (2005, 2011, 2017, 2023):
                    feet.add(b)
                    supports.add(a)
                elif 1000 <= a < 2000 and b != dock["surfaces"][0]:
                    impacts.add((a, b))
            if (100 <= a <= detour.BOX_ID and 1000 <= b < 5000) or (
                2000 <= a < 2900 and 4000 <= b < 5000
            ):
                impacts.add((a, b))
        trace.append({"t": t, "positions": actors, "deck": deck, "belly": belly})
        if settings.detour:
            trace[-1]["yaw"] = next(
                o["rotation"][1] for o in state["shapes"] if o["id"] == 1032
            )
        if dock:
            trace[-1]["steps"] = sorted(feet)
            trace[-1]["support"] = sorted(supports)
            if crossing is None and rear_on_deck and front_on_landing:
                crossing = t
                if not pipe:
                    ed.view_look(eye=[0.59, 0.91, -1.31], target=[0.29, 0.59, -2.55])
                    ed.view_screenshot(
                        file=str(stills / "handoff.png"), clean=True, marks=False
                    )
        if tick % 60 == 0:
            if (
                current.get("launch")
                and t > current["launch"] + 4
                and actors["E58"][1] < 0.90
            ):
                raise RuntimeError("Flight stalled after launch")
            print(
                t,
                current.get("stage"),
                *(
                    f"{k} " + ",".join(f"{v:.2f}" for v in pt)
                    for k, pt in actors.items()
                ),
                flush=True,
            )
        if director and tick < settings.seconds * 60:
            contacts = director.layers and director.layers["contacts"]
            director.frame(ed, t, actors, current)
            if director.layers["contacts"] and not contacts:
                # Publish the same paused pose again with contact data for the first insert.
                ed.sim_step(frames=0, state=False)
            if settings.storyboard and tick % 60 == 0:
                ed.view_screenshot(
                    file=str(stills / f"shot-{int(t):02}.png"),
                    clean=True,
                    marks=False,
                    width=600,
                )
        if pipe and tick < settings.seconds * 60 and not director:
            eye, target = camera(t, actors, current)
            ed.view_look(eye=eye, target=target)
        if pipe and tick < settings.seconds * 60:
            ed.view_screenshot(file=str(frame), clean=True, marks=False)
            png = frame.read_bytes()
            pipe.write(png)
            if tick % 60 == 0 and not settings.detour:
                prefix = "stairs" if dock else "frame"
                (OUT / f"{prefix}-{int(t):02}.png").write_bytes(png)
    if dock and not pipe:
        ed.view_look(eye=[2.0, 1.36, -0.64], target=[2.78, 0.64, -2.55])
        ed.view_screenshot(file=str(stills / "arrival.png"), clean=True, marks=False)
    ed.sim_stop()
    return {
        "cuts": director.cuts if director else [],
        "crossing": crossing,
        "dock": dock,
        "stages": stages,
        "trace": trace,
        "engine": state["engine"],
        "impacts": sorted(impacts),
        "detour": settings.detour,
    }


def verify_detour(report):
    """Check the second departure against actual motion, independently of the plugin."""
    trace, end = report["trace"], report["stages"][-1]
    release = end.get("lumi")
    if not end.get("bypass") or not release or release <= end["clear"]:
        raise RuntimeError("Lumi was not released after Go2")
    initial = FLEET["Lumi"][4]
    waiting = [r for r in trace if r["t"] <= release]
    drift = max(math.dist(r["positions"]["Lumi"][::2], initial) for r in waiting)
    run = math.dist(initial, trace[-1]["positions"]["Lumi"][::2])
    if drift >= 0.05 or run < 2.9:
        raise RuntimeError(f"Premature or missing Lumi run: {drift=:.3f}, {run=:.3f}")
    for name, goal in (("Go2", report["dock"]["goal"]), ("E58", FLEET["E58"][5])):
        if math.dist(waiting[-1]["positions"][name], goal) >= 0.25:
            raise RuntimeError(f"Lumi started before {name} reached its goal")
    vehicles = [r["positions"]["Husky"] for r in waiting]
    # A disc enclosing the horizontal deck corners, with a margin for pitch.
    gap = min(map(detour.distance_to_box, vehicles)) - 0.76
    offset = max(p[2] - detour.START[1] for p in vehicles)
    if gap <= 0 or offset <= 1 or vehicles[-1][0] <= detour.BOX[0]:
        raise RuntimeError("Husky did not clear the crate")
    if any(not (r["deck"] and r["belly"]) for r in waiting
           if 2 <= r["t"] and r["positions"]["Husky"][0] < detour.APPROACH[0]):
        raise RuntimeError("A passenger lost contact during the bypass")
    report["metrics"] = {
        "planner": detour.PLANNER,
        "nav2_poses": len(json.loads(detour.PLAN.read_text())["path"]),
        "deck_clearance_bound_m": gap,
        "lateral_offset_m": offset,
        "lumi_departure_s": release,
        "lumi_standby_drift_m": drift,
        "lumi_displacement_m": run,
    }
    print(report["metrics"])


def dog_drift(row):
    car = row["positions"]["Husky"]
    yaw = math.radians(row.get("yaw", 0))
    berth = [car[0] + DOG_X * math.cos(yaw), car[2] - DOG_X * math.sin(yaw)]
    return math.dist(row["positions"]["Go2"][::2], berth)


def verify(report, blind=False):
    """Check the transported payload, clearance interlock and sustained arrival independently."""
    stages, trace = report["stages"], report["trace"]
    if not stages or not stages[-1]["launch"]:
        raise RuntimeError("No launch event")
    end = stages[-1]
    launch = end["launch"]
    carried = [
        row["positions"]["E58"]
        for row in trace
        if 2 <= row["t"] <= launch and row["deck"] and row["belly"]
    ]
    if not carried or math.dist(carried[0][::2], carried[-1][::2]) < 2.8:
        raise RuntimeError("No measured carriage on deck")
    if report.get("impacts"):
        raise RuntimeError(f"Obstacle contacts: {report['impacts']}")
    dock = report.get("dock")
    if dock:
        if not end["clear"] or end["clear"] <= launch:
            raise RuntimeError("No departure after launch")
        if not report.get("crossing") or report["crossing"] <= end["clear"]:
            raise RuntimeError("No simultaneous support on deck and landing")
        parked = [r for r in trace if r["t"] >= launch]
        if any(abs(r["positions"]["Husky"][0] - dock["park"]) > 0.09 for r in parked):
            raise RuntimeError("Carrier moved away from dock")
        touched = {s for row in parked for s in row["steps"]}
        print("Walking surfaces touched by legs:", sorted(touched))
        if touched != set(dock["surfaces"]):
            raise RuntimeError("Missing leg contacts on stairs")
    elif blind:
        if end["clear"] is not None or trace[-1]["t"] < launch + 16:
            raise RuntimeError(
                "Missing lidar must keep Go2 on standby after the flight"
            )
    elif not end["clear"] or end["clear"] <= launch or end["scans"] < 4:
        raise RuntimeError("No confirmed survey")
    waiting = [row for row in trace if blind or row["t"] <= end["clear"]]
    drift = max(map(dog_drift, waiting))
    if not drift < 0.20:
        raise RuntimeError(f"Go2 left early: {drift:.3f} m")
    print(
        f"Deck travel {math.dist(carried[0][::2], carried[-1][::2]):.3f} m, standby drift {drift:.3f} m"
    )
    if report.get("detour"):
        verify_detour(report)
    tail = [row for row in trace if row["t"] >= trace[-1]["t"] - 2]
    for name, radius in [("Husky", 0.18), ("E58", 0.20), ("Lumi", 0.08), ("Go2", 0.28)]:
        if name == "Go2" and blind:
            continue
        points = [row["positions"][name] for row in tail]
        goal = FLEET[name][5]
        if dock and name == "Go2":
            goal = dock["goal"]
            if not all(dock["surfaces"][-1] in r["steps"] for r in tail):
                raise RuntimeError("No sustained support on upper landing")
        if dock and name == "Husky":
            goal = (dock["park"], goal[1], dock["z"])
        error = max(math.dist(p[::2], goal[::2]) for p in points)
        print(f"{name} max XZ error over final 2 s: {error:.3f} m")
        if not error < radius or not all(
            abs(p[1] - goal[1]) < FLEET[name][6] / 2 for p in points
        ):
            raise RuntimeError(f"{name} missed its marker")


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("seconds", type=int, nargs="?")
    args.add_argument("--film", action="store_true")
    args.add_argument("--storyboard", action="store_true")
    args.add_argument("--fps", type=int, choices=[12, 15, 20, 30, 60], default=30)
    variant = args.add_mutually_exclusive_group()
    variant.add_argument("--blind", action="store_true")
    variant.add_argument("--stairs", action="store_true")
    variant.add_argument("--detour", action="store_true")
    args.add_argument("--portrait", action="store_true")
    settings = args.parse_args()
    settings.stairs |= settings.detour
    if settings.seconds is None:
        settings.seconds = 72 if settings.detour else 46
    if settings.seconds <= 0:
        args.error("seconds must be positive")
    if hasattr(os, "sched_getaffinity"):
        cores = 2 if settings.film else 1
        os.sched_setaffinity(0, sorted(os.sched_getaffinity(0))[:cores])
    OUT.mkdir(parents=True, exist_ok=True)
    if (ROOT / "build/grab-release/kinetica").is_file():
        os.environ.setdefault(
            "KE_EDITOR_BIN", str(ROOT / "build/grab-release/kinetica")
        )
    os.environ.update(
        PYTHONDONTWRITEBYTECODE="1",
        OPENBLAS_NUM_THREADS="1",
        KP_THREADS="1",
        KE_PHYSICS_THREADS="1",
    )
    with (
        tempfile.TemporaryDirectory() as folder,
        socket.socket() as sock,
        ExitStack() as stack,
    ):
        tmp = Path(folder)
        events = tmp / "events.jsonl"
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        sock.close()
        os.environ.update(KE_EDITOR_PORT=str(port), KE_API_TOKEN=os.urandom(24).hex())
        env = {
            "XDG_CONFIG_HOME": folder,
            "XDG_DATA_HOME": folder,
            "KE_JOURNAL": str(tmp / "test.jsonl"),
            "KE_YARD_EVENTS": str(events),
            "KE_YARD_MUTE_LIDAR": str(int(settings.blind)),
        }
        ed = stack.enter_context(
            hidden(port, plugins=str(ROOT / "examples/plugins"), env=env)
        )
        name = "blind" if settings.blind else "Stairs" if settings.stairs else "Terminal"
        if settings.detour:
            name = "Detour"
        video = (
            stack.enter_context(encoder(OUT / (name + ".mp4"), settings.fps))
            if settings.film
            else None
        )
        report = run(ed, settings, tmp, events, video.stdin if video else None)
        if settings.portrait:
            return
        # A numerical check must not replace a film's frame-by-frame edit list.
        suffix = "" if settings.film or not settings.detour else "-check"
        report_path = OUT / (name + suffix + ".json")
    if video and video.returncode:
        raise RuntimeError("Video encoding failed")
    print(report["stages"])
    try:
        verify(report, settings.blind)
        report["verified"] = True
    finally:
        report_path.write_text(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
