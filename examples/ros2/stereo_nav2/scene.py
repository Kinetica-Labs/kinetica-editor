"""Derive an isolated Nav2 graph from the stereo corridor without altering the example."""
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOURCE = ROOT/"examples/scenes/two_wheels_stereo.kscene"

# Surveyed spawn transform. Only the user's goal and overlays need world coordinates.
X0, Z0, A = -.00320922, -4.14008589, math.radians(7.06604019)

# Node workers inspect the exact signature, so an unconnected goal port is insufficient.
CHECKPOINT_ENTRY = """def compute(camera: StereoCamera, attitude: BodyQuaternion, wheel: Angle, pitch: Angle,
            speed_mps: float, *, dt: float) -> Stick:
    return exchange(camera, attitude, wheel, pitch, speed_mps, None, dt)
"""

ROUTE_ENTRY = """class Signals(NamedTuple):
    offset: float
    heading: Angle
    curve: float
    ahead: float
    speed_mps: float
    yaw_rate: AngularSpeed
    limit_mps: float
    enabled: float


def compute(camera: StereoCamera, attitude: BodyQuaternion, wheel: Angle, pitch: Angle,
            speed_mps: float{goal_port}, *, dt: float) -> Signals:
    data = receive(camera, attitude, wheel, pitch, speed_mps, {goal_value}, dt)
    return Signals(*data) if data and len(data) == 8 else Signals(*([0.]*8))
"""


def world(x, y):
    return (X0+x*math.cos(A)+y*math.sin(A), Z0+x*math.sin(A)-y*math.cos(A))


def local(x, z):
    return ((x-X0)*math.cos(A)+(z-Z0)*math.sin(A), (x-X0)*math.sin(A)-(z-Z0)*math.cos(A))


def arena_blocks():
    # Tall textured surfaces for passive stereo, with a contrasting top edge.
    blocks = []
    for i, (x, y, width, depth) in enumerate([
        (2.7, 2.45, 9.4, .14), (2.7, -2.45, 9.4, .14),
        (2.2, 1.05, .22, 2.6), (5.45, -1.45, .22, 1.8),
        (-1., -1.65, .46, .46), (-1., 1.6, .46, .46), (3.3, -1.87, .46, .46),
        (4.2, 1.25, .46, .46), (6.65, .48, .46, .46)]):
        x, z = world(x, y)
        pillar = width == depth
        shape, name = ("cylinder", "Столб") if pillar else ("box", "Стена")
        h = 1.35 if pillar else 1.12
        for cap in (0, 1):
            label = "Кант" if cap else name
            color = ("1 .48 .12" if pillar else ".1 .8 .84") if cap else ".31 .43 .56"
            extra = "" if cap else ('  texture kind speckle repeats 4 file ""\n'
                                     '  collider kind auto fit 1 size .2 .2 .2 offset 0 0 0 rotation 0 0 0\n')
            blocks.append(f'entity "{label} {i+1}"\n  object id {100+i*2+cap} visible 1 locked 1\n'
                          f'  shape {shape} size {width} {.042 if cap else h} {depth} '
                          f'position {x} {h+.021 if cap else h/2} {z} rotation 0 {-math.degrees(A)} 0 '
                          f'color {color}\n{extra}end\n')
    return "".join(blocks)


def empty_arena():
    floor = SOURCE.read_text().split('entity "Корпус"')[0].replace('"../models/', '"'+str(ROOT/'examples/models')+'/')
    return floor.replace("size 40 3 40", "size 40 6 40") + arena_blocks()


def prepare(directory, endpoint, goal, arena=False, mapped=False, brain=False, interactive=False):
    if brain and not mapped:
        raise ValueError("The route pilot requires a surveyed map")
    scene = directory/"Stereo-Nav2.kscene"
    code = Path(str(scene)+".graph")
    code.mkdir()
    data = SOURCE.read_text().replace('"../models/', '"'+str(ROOT/'examples/models')+'/')
    if arena:
        data = data[:data.index('entity "Стена 100"')]+arena_blocks()
    x, z = world(*goal[:2])
    fixed = mapped and not interactive
    if fixed:
        # A floor decal marks the operator's checkpoint. Neither a sensor nor a graph input.
        data += (f'entity "Точка осмотра"\n  object id 780 visible 1 locked 1\n'
                 f'  shape cylinder size 0.42 0.006 0.42 position {x} 0.004 {z} rotation 0 0 0 '
                 'color 0.12 1 0.54\nend\n')
    else:
        data += (f'entity "Куб-цель Nav2"\n  object id 780 visible 1 locked 0\n'
                 f'  shape box size 0.36 0.36 0.36 position {x} 1.35 {z} rotation 0 0 0 '
                 'color 0.12 1 0.54 opacity 0.44\n  goal effector 2\nend\n')
    scene.write_text(data)
    graph = json.loads(Path(str(SOURCE)+".graph.json").read_text())
    if not brain:
        graph["nodes"] = [n for n in graph["nodes"] if n["id"] != 17]
    graph["wires"] = [w for w in graph["wires"] if not {17, 23}.intersection((w["from"], w["to"]))]
    nodes = {n["id"]: n for n in graph["nodes"]}
    nodes[23].update(name="Стерео → Nav2 → cmd_vel", file="adapter.py", x=1190, y=-256,
                     inputs=["camera", "attitude", "wheel", "pitch", "speed_mps", "goal"],
                     channels=["camera", "bodyOrientation", "angle", "angle", "value", "position"],
                     outputs=["throttle", "turn"], returns=["value", "value"])
    nodes[24].update(x=545, y=-335)
    if mapped:
        nodes[23]["name"] = "Карта + стерео → Nav2"
    if fixed:
        nodes[23]["inputs"].pop()
        nodes[23]["channels"].pop()
    else:
        graph["nodes"].append({"id": 16, "name": "Куб-цель", "type": "body", "object": 780, "x": 545, "y": -500,
                                   "inputs": [], "outputs": ["position", "orientation"], "properties": {}, "hidden": ["out1"]})
        graph["wires"].append({"from": 16, "out": 0, "to": 23, "in": 5})
    driver = 17 if brain else 23
    if brain:
        names = ["offset", "heading", "curve", "ahead", "speed_mps", "yaw_rate", "limit_mps", "enabled"]
        kinds = ["value", "angle", "value", "value", "value", "angularSpeed", "value", "value"]
        nodes[23].update(name="Карта + стерео → маршрут", x=1070, outputs=names, returns=kinds)
        nodes[17].update(name="Пилот · MLP", x=1415, inputs=names, channels=kinds)
        for i in range(len(names)):
            graph["wires"].append({"from": 23, "out": i, "to": 17, "in": i})
        (code/"pilot.py").write_bytes((HERE/"pilot.py").read_bytes())
        for name in ("drive.py", "policy.py", "model_course.json"):
            (code/name).write_bytes((ROOT/"examples/scenes/two_wheels_route.kscene.graph"/name).read_bytes())
    for source, out, target, port in [(24, 0, 23, 0), (1, 3, 23, 1), (22, 2, 23, 2),
                                       (22, 0, 23, 3), (22, 4, 23, 4), (driver, 0, 4, 0), (driver, 1, 4, 1)]:
        graph["wires"].append({"from": source, "out": out, "to": target, "in": port})
    for name in ("fusion.py", "balance.py"):
        source = Path(str(SOURCE)+".graph")/name
        (code/name).write_text(source.read_text().replace("Path(__file__)", f"Path({str(source)!r})"))
    adapter = (HERE/"adapter.py").read_text()
    if brain:
        entry = ROUTE_ENTRY.format(goal_port="" if fixed else ", goal: Position",
                                   goal_value="None" if fixed else "goal")
        adapter = adapter.partition("def compute(")[0] + entry
    elif fixed:
        adapter = adapter.partition("def compute(")[0] + CHECKPOINT_ENTRY
    (code/"adapter.py").write_text(adapter)
    (code/"endpoint").write_text(endpoint)
    Path(str(scene)+".graph.json").write_text(json.dumps(graph, ensure_ascii=False, indent=2))
    return scene
