"""Assemble the four original DEPZ mechanisms and a single dock in a new scene."""

import argparse
import json
import math
import re

import detour
from stairs import make_steps
from yard import CONTAINERS, CRATES, DOG_X, DRONE_X, FLEET, FOLD, HERE, SCENE, SCENES

KEEP = {
    "Husky": set(range(32, 59)) | set(range(63, 68)),
    "Go2": set(range(2, 42)) | {59, 114, 116} | set(range(61, 88)),
    "Lumi": set(range(3, 19))
    | {25, 26, 27, 29, 32, 33, 34, 36, 37, 38, 111, 112, 124, 125},
    "E58": set(range(3, 20))
    | set(range(21, 30))
    | {31, 32, 201, 205, 417, 418, 419, 420, 460, 461, 464, 465}
    | set(range(440, 448)),
}
REFERENCES = [
    "id",
    "parent",
    "a",
    "b",
    "joint",
    "battery",
    "effector",
    "imu",
    "fix",
    "goal",
    "gnss",
    "drag",
    "shaft",
    "thrust",
    "left",
    "right",
    "left_encoder",
    "right_encoder",
    "jack",
    "neck",
    "front_left",
    "front_right",
    "rear_left",
    "rear_right",
]
REFERENCES += [f"{k}_{n}" for n in range(1, 5) for k in ("thrust", "moment")]


def vec(values):
    return " ".join(f"{v:.8g}" for v in values)


def chassis_line(ident, line):
    """Restore native A200 meshes, track and wheelbase in the teaching drivetrain."""
    if ident == 32:
        return (
            line.replace(
                "1.35 0.24 0.56 position 0 0.291", ".86 .22 .40 position 0 .276"
            )
            .replace("mass 12", "mass 44")
            .replace(
                "body_length 1.85 body_width 1.5", "body_length 1.18 body_width .68"
            )
        )
    if ident == 63:
        return line.replace(
            "1.7321483 0.32930785 0.94 position 0 0.05809111",
            "0.9854 .254568 .59 position 0 0",
        )
    if ident in range(64, 68):
        return line.replace("0.46 0.2 0.46", ".355598 .1143 .355598")
    if 33 <= ident <= 48:
        index = (ident - 33) % 8 // 2
        x = 0.256 if index < 2 else -0.256
        sign = 1 if index % 2 == 0 else -1
        hub = ident < 41
        if line.startswith("  shape "):
            dims = (0.08, 0.08, 0.08) if hub else (0.355598, 0.1143, 0.355598)
            centre = (x, 0.1778, sign * (0.175 if hub else 0.275))
            return (
                line.split("size ")[0]
                + "size "
                + vec(dims)
                + " position "
                + vec(centre)
                + " rotation "
                + line.split(" rotation ")[1]
            )
        if line.startswith("  link "):
            anchor = (x, -0.0982, sign * 0.135) if hub else (0, 0.04, 0)
            line = re.sub(
                "anchor_a .*? frame_a",
                "anchor_a 0 " + ("-.04" if hub else "-.06") + " 0 frame_a",
                line,
            )
            return re.sub(
                "anchor_b .*? frame_b", "anchor_b " + vec(anchor) + " frame_b", line
            )
        return line.replace("2200 damping 115", "12000 damping 320")
    return line


def mechanism(name, origin):
    title, offset, body, marker, (x, z), goal, size, colour = FLEET[name]
    if name in ("Husky", "Go2", "E58"):
        x, z = origin
        x += {"Husky": 0, "Go2": DOG_X, "E58": DRONE_X}[name]
    source = (SCENES / (title + ".kscene")).read_text()
    for block in re.findall(r'(?ms)^\w+ "[^\n]+"\n  object id .*?^end$', source):
        ident = int(block.splitlines()[1].split()[2])
        if ident not in KEEP[name]:
            continue
        lines = []
        for line in block.splitlines():
            if name == "Husky":
                line = chassis_line(ident, line)
            if line.startswith(
                (
                    "  component arena.",
                    "  component lumi_follow.face",
                    "  component lumi_follow.motor_scope",
                )
            ):
                continue
            if name == "Go2" and line.startswith("  encoder "):
                # Quadrature counts start at zero in the installed pose.
                line = line.replace("reference 0.9", f"reference {FOLD}").replace(
                    "reference -1.8", f"reference {-2 * FOLD}"
                )
            if name == "Go2" and line.startswith("  drive "):
                line = line.replace("target 0.9 ", f"target {FOLD} ").replace(
                    "target -1.8 ", f"target {-2 * FOLD} "
                )
            if name == "E58" and line.startswith("  rigid "):
                line = re.sub(
                    r"angular_velocity 0 [^ ]+ 0", "angular_velocity 0 0 0", line
                )
            if line.startswith("  component "):
                line = re.sub(r"component \w+\.", "component depz_yard.", line).replace(
                    " lidar 69", " lidar 0 gnss 75"
                )
            if line.startswith(("  object ", "  link ", "  bridge ", "  component ")):
                line = re.sub(
                    r"\b(" + "|".join(REFERENCES) + r") (\d+)\b",
                    lambda m: (
                        m[1] + " " + str(offset + int(m[2])) if int(m[2]) else m[0]
                    ),
                    line,
                )
            if line.startswith("  shape ") and " parent " not in block.splitlines()[1]:
                parts = line.split()
                start = parts.index("position") + 1
                if name == "Go2":
                    # FK of the two equal 213 mm links. Put the trunk 1 mm above
                    # the deck, with all twelve joint anchors already coincident.
                    height = 0.476 + 0.004 + 0.1857 / 2 + 0.001
                    if ident in (4, 5, 10, 11, 16, 17, 22, 23):
                        thigh = ident % 2 == 0
                        hip = 0.1881 if ident < 15 else -0.1881
                        parts[start] = str(hip - 0.1065 * math.sin(FOLD))
                        height -= (1 if thigh else 3) * 0.1065 * math.cos(FOLD)
                        parts[start + 6] = str(math.degrees(-FOLD if thigh else FOLD))
                    parts[start + 1] = str(height)
                if name == "E58":
                    parts[start + 1] = str(float(parts[start + 1]) + 0.455)
                for i, delta in [(start, x), (start + 2, z)]:
                    parts[i] = f"{float(parts[i]) + delta:.10g}"
                line = "  " + " ".join(parts)
            lines.append(line)
        yield "\n".join(lines)
    visible = int(name == "Go2")
    yield f"""entity "Цель · {name}"
  object id {offset + marker} visible {visible} locked {1 - visible}
  shape box size {vec([size] * 3)} position {vec(goal)} rotation 0 0 0 color {vec(colour)} opacity 0.18
  goal effector {offset + body}
end"""
    if not visible:
        return
    yield f"""entity "Контур · {name}"
  object id {offset + 900} visible 1 locked 0 parent {offset + marker}
  shape mesh file "../models/depz-yard/cube_edges.obj" size {vec([size * 1.01] * 3)} position 0 0 0 rotation 0 0 0 color {vec(colour)}
  emission color {vec(colour)} intensity 1.25
end"""


def loaded_drive(ident, block):
    # Loaded skid steering needs more axle torque than the 3S teaching drive.
    if ident in (1042, 1044, 1046, 1048):
        block = block.replace(
            "voltage 12 resistance 0.82 constant 1.15",
            "voltage 24 resistance 0.82 constant 2.4",
        )
    if ident == 1049:
        block = block.replace("series 3 parallel 1", "series 6 parallel 4")
    if ident in (1050, 1052, 1054, 1056):
        block = block.replace("limit 9 ", "limit 14 ")
    return block


def carrier(blocks):
    """First exercise. One movable goal, one controller, both payloads passive."""
    for block in blocks:
        match = re.search(r"^  object id (\d+)", block, re.MULTILINE)
        if not match:
            yield block
            continue
        ident = int(match[1])
        if (
            ident in (150, 2043, 2900, 4030)
            or 3000 <= ident < 4000
            or block.startswith(('entity "Путь · ', 'entity "Док · '))
        ):
            continue
        if ident == 1060:
            yield """entity "Цель · Husky"
  object id 1060 visible 1 locked 0
  shape box size .80 .80 .80 position -.55 .40 -2.55 rotation 0 0 0 color 1 .45 .035 opacity .28
  goal effector 1032
end"""
            continue
        block = loaded_drive(ident, block)
        if ident == 1032:
            block = block.replace(
                "depz_yard.path_follower", "car_path_follow.path_follower"
            )
            block = block.replace("lidar 0 gnss", "lidar 1076 gnss")
        if 2000 <= ident < 5000:
            if block.startswith(("force ", "sensor ")):
                continue
            block = re.sub(r"^  component .*\n", "", block, flags=re.MULTILINE)
        yield block
    yield """sensor "Husky · передний лидар"
  object id 1076 visible 1 locked 0 parent 1032
  pose position .524 .055 0 rotation -90 0 0 color .8 .84 .9
  lidar noise 1 seed 303
  model "RPLIDAR A1"
  spec rays_h 360 fov_h_deg 360 rays_v 1 fov_v_deg 0 min_m .15 max_m 12 accuracy_mm 0 accuracy_pct 2 rate_hz 5.5 mass_kg .17
end"""


def stair_scene(blocks, seed):
    steps = list(make_steps(seed, 0.30, -2.55, 4.20, 0.458))
    for block in blocks:
        if block.startswith(
            ('entity "Приёмная эстакада"', 'entity "Док · Go2"', 'entity "Путь · Go2"')
        ):
            continue
        if block.startswith('entity "Цель · Go2"'):
            block = re.sub(
                r"position [^\n]*? rotation",
                f"position 3.58 {steps[-1][2] + 0.29} -2.55 rotation",
                block,
            )
        yield block
    for i, (a, b, h, z) in enumerate(steps):
        tint = ".20 .32 .39" if i % 2 == 0 else ".30 .44 .51"
        yield f"""entity "Переход · {i + 1}"
  object id {8000 + i} visible 1 locked 0
  tags walk_surface
  shape box size {b - a} {h} 1.60 position {(a + b) / 2} {h / 2} {z} rotation 0 0 0 color {tint}
  collider kind box fit 1 size {b - a} {h} 1.60 offset 0 0 0 rotation 0 0 0
  rigid density 500 friction .7 restitution 0 fixed 1 velocity 0 0 0 angular_velocity 0 0 0
end"""
        yield f"""entity "Кромка · {i + 1}"
  object id {8100 + i} visible 1 locked 1 parent {8000 + i}
  shape box size .028 .001 1.56 position {(a - b) / 2 + 0.016} {h / 2 + 0.0005} 0 rotation 0 0 0 color 1 .62 .06
  emission color 1 .44 .02 intensity .38
end"""


def build(seed=7, stairs_only=False, bypass=False):
    origin = detour.START if bypass else FLEET["Husky"][4]
    blocks = [
        """# Kinetica scene (Kinetica 0.3.1)
world gravity 0 -9.81 0 size 20 8 16 duration 120
physics engine kinetica-physics substeps 32 sleeping 0 continuous 1 solver box_step
entity "Терминал · бетон"
  object id 1 visible 1 locked 1
  shape plane size 50 0.02 50 position 0 -0.011 0 rotation 0 0 0 color 0.65 0.72 0.81
  texture kind image repeats 0.28 file "../models/depz-yard/concrete.jpg"
  collider kind auto fit 1 size 1 1 1 offset 0 0 0 rotation 0 0 0
end"""
    ]
    blocks.append(f"""entity "Husky · посадочная палуба"
  object id 1080 visible 1 locked 0
  shape box size 1.18 0.036 0.68 position {origin[0]-0.07:.4f} 0.458 {origin[1]} rotation 0 0 0 color .09 .18 .23
  collider kind box fit 1 size 1.18 .036 .68 offset 0 0 0 rotation 0 0 0
  rigid density 100 friction 1.2 restitution 0 fixed 0 velocity 0 0 0 angular_velocity 0 0 0 mass 2.95
end
joint "Husky · крепление палубы"
  object id 1081
  link a 1080 b 1032 anchor_a 0 0 0 frame_a 0 0 0 anchor_b -.07 .182 0 frame_b 0 0 0
end
sensor "Husky · RTK"
  object id 1075 visible 1 locked 0 parent 1032
  pose position 0 .29 0 rotation 0 90 90 color .8 .84 .9
  gnss noise 1 seed 337
  model "ZED-F9P RTK"
  spec rate_hz 7 h_acc_m .011 v_acc_m .011 vel_acc_m_s .05 corr_s 60 ttff_s 2 mass_kg 0
end""")
    for side in (-1, 1):
        blocks.append(f"""entity "Палуба · бортовой огонь"
  object id {1086 + side} visible 1 locked 0 parent 1080
  shape box size 1.15 .004 .016 position 0 .018 {side * 0.32} rotation 0 0 0 color .12 .85 1
  emission color .12 .85 1 intensity 2
end""")
    blocks.append("""entity "Приёмная эстакада"
  object id 150 visible 1 locked 1
  shape box size 3.78 .458 4.18 position 2.19 .229 -1.39 rotation 0 0 0 color .21 .31 .38
  collider kind box fit 1 size 3.78 .458 4.18 offset 0 0 0 rotation 0 0 0
  rigid density 500 friction .7 restitution 0 fixed 1 velocity 0 0 0 angular_velocity 0 0 0
end""")
    blocks.append("""entity "Husky · опоры грузовой платформы"
  object id 1088 visible 1 locked 0 parent 1080
  shape mesh file "../models/depz-terminal/roof.obj" size 1.02 .043 .48 position 0 -.039 0 rotation 0 0 0 color .14 .23 .29
end""")
    for name in FLEET:
        for block in mechanism(name, origin):
            if bypass and name == "Husky":
                block = loaded_drive(int(block.splitlines()[1].split()[2]), block)
            blocks.append(block)
    for i, (x, z, w, d, h) in enumerate(detour.OBSTACLES if bypass else CONTAINERS + CRATES):
        box = i >= len(CONTAINERS)
        model = "depz-crates/1_crate.obj" if box else "depz-yard/container.obj"
        texture = (
            "depz-crates/crate.png"
            if box
            else 'depz-yard/container.jpg" normal_file "../models/depz-yard/container_normal.jpg'
        )
        tint = (
            "1 1 1"
            if box
            else ["0.66 0.86 1", "1 0.58 0.26", "0.25 0.72 0.81", "1 0.65 0.29"][i]
        )
        for level in range(2 if i in (0, 3, 8) else 1):
            challenge = bypass and 100 + 2 * i + level == detour.BOX_ID
            label = "Ящик · объезд Nav2" if challenge else f'{"Ящик DEPZ" if box else "Контейнер"} · {i + 1}.{level + 1}'
            tag = "\n  tags nav2_obstacle" if challenge else ""
            blocks.append(f'''entity "{label}"
  object id {100 + 2 * i + level} visible 1 locked 1{tag}
  shape mesh file "../models/{model}" size {vec([max(w, d)] * 3)} position {vec([x, h * (level + 0.5), z])} rotation 0 {90 if d > w else 0} 0 color {tint}
  texture kind image repeats 1 file "../models/{texture}" uv 1
  collider kind box fit 0 size {vec([max(w, d), h, min(w, d)])} offset 0 0 0 rotation 0 0 0
end''')
    for i, (turn, rgb, intensity) in enumerate(
        [("45 -135 -25", ".92 .90 1", 1.48), ("38 32 0", ".57 .79 1", 0.92)]
    ):
        blocks.append(f"""light "Свет · {i + 1}"
  object id {200 + i} visible 1 locked 1
  pose position 0 5 0 rotation {turn} color {rgb}
  kind sun intensity {intensity} range 16 cone 40 softness 14 shadows {1 - i}
end""")

    def paint(label, x, z, width, depth, rgb, angle=0):
        blocks.append(f'''entity "{label}"
  object id {5000 + len(blocks)} visible 1 locked 1
  shape box size {width} 0.002 {depth} position {x} {0.459 if ("Go2" in label and x > 0.30) else 0.001} {z} rotation 0 {angle} 0 color {vec(rgb)}
  emission color {vec(rgb)} intensity 0.32
end''')

    for z in (-4.02, 4.20):
        paint("Граница дока", 0, z, 10.15, 0.055, (1, 0.61, 0.08))
        for i in range(-15, 16):
            paint("Штрих", i * 0.33, z + 0.14, 0.055, 0.21, (1, 0.65, 0.09), -35)
    routes = json.loads((HERE / "routes.json").read_text())
    if bypass:
        routes["Husky"] = detour.route()
    for name, route in routes.items():
        *_, goal, size, c = FLEET[name]
        for (x, z), (u, v) in zip(route[::8], route[3::8]):
            paint(
                "Путь · " + name,
                x,
                z,
                0.145,
                0.037,
                c,
                math.degrees(math.atan2(z - v, u - x)),
            )
        for sign in (-1, 1):
            r = size * 0.66
            paint("Док · " + name, goal[0] + sign * r, goal[2], 0.036, 2 * r, c)
            paint("Док · " + name, goal[0], goal[2] + sign * r, 2 * r, 0.036, c)

    def beam(label, pos, dims, rgb, light=0):
        glow = f"\n  emission color {vec(rgb)} intensity {light}" if light else ""
        blocks.append(f'''entity "{label}"
  object id {6000 + len(blocks)} visible 1 locked 1
  shape box size {vec(dims)} position {vec(pos)} rotation 0 0 0 color {vec(rgb)}{glow}
end''')

    steel = (0.12, 0.18, 0.23)
    amber = (1, 0.44, 0.055)
    cyan = (0.20, 0.91, 1)
    for i, (x, z, c) in enumerate(
        [
            (-4.9, -4.15, amber),
            (4.9, -4.15, cyan),
            (-5.25, 2.9, cyan),
            (5.25, 2.9, amber),
        ]
    ):
        beam("Опора", (x, 1.55, z), (0.095, 3.1, 0.095), steel)
        beam("Плафон", (x, 3.10, z), (0.22, 0.13, 1.10), steel)
        beam("Фонарь", (x, 3.028, z), (0.21, 0.024, 1.02), c, 2.3)
        beam("Маяк", (x, 2.25, z), (0.104, 1.05, 0.104), c, 1.25)
        blocks.append(f"""light "Док · прожектор {i + 1}"
  object id {210 + i} visible 1 locked 1
  pose position {x * 0.81} 2.85 {z * 0.86} rotation 0 0 0 color {vec(c)}
  kind point intensity 2.9 range 6 cone 40 softness 10 shadows 0
end""")
    for x in (-4.5, 4.5):
        beam("Козловой кран", (x, 3.55, -7.5), (0.48, 7.1, 0.56), amber)
        beam("Сигнал", (x, 7.46, -7.5), (0.18, 0.18, 0.18), (1, 0.04, 0.015), 2)
    beam("Ферма", (0, 7.06, -7.5), (12.6, 0.56, 0.55), amber)
    beam("Рельс", (0, 6.73, -7.5), (12.6, 0.12, 0.48), steel)
    for i in range(5):
        beam(
            "Линия крана",
            (i * 2.4 - 4.8, 7.05, -7.205),
            (1.4, 0.07, 0.03),
            (0.99, 0.89, 0.58),
            1.5,
        )
    for side in (-1, 1):
        rail = -7.51 if bypass and side < 0 else side * 5.3
        beam(
            "Световая полоса", (rail, 0.07, -0.43), (0.035, 0.06, 5.95), cyan, 1.1
        )
        beam("Габариты", (side * 3.08, 2.31, -4.33), (5.78, 0.055, 0.05), amber, 1.4)
    for i in range(12):
        x = -19 + i * 3.4
        height = 4 + ((i * 17) % 5)
        beam(
            "Дальний склад",
            (x, height / 2, -15),
            (3.32, height, 2),
            (0.08, 0.115, 0.16),
        )
        for j in range(3):
            beam(
                "Окна",
                (x, height - 0.6 - j * 0.8, -13.99),
                (2.75, 0.095, 0.025),
                (0.33, 0.57, 0.74),
                0.72,
            )
    if bypass:
        detour.SCENE.write_text("\n".join(stair_scene(blocks, seed)) + "\n")
        print(detour.SCENE)
        return
    if not stairs_only:
        SCENE.write_text("\n".join(blocks) + "\n")
        print(SCENE)
        first = SCENES / "DEPZ-Carrier.kscene"
        first.write_text("\n".join(carrier(blocks)) + "\n")
        print(first)
    stairs = SCENES / "DEPZ-Stairs.kscene"
    stairs.write_text("\n".join(stair_scene(blocks, seed)) + "\n")
    print(stairs)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=7)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--stairs-only", action="store_true")
    modes.add_argument("--detour", action="store_true")
    args = parser.parse_args()
    build(args.seed, args.stairs_only, args.detour)
