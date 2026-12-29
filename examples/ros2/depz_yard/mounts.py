"""Build the roof frame with Blender. X forward, Y up in exported OBJ."""

from pathlib import Path

import bpy

root = Path(__file__).resolve().parents[2]
assets = root / "models/depz-terminal"


def beam(name, x, y, z, length, height, width, bevel):
    bpy.ops.mesh.primitive_cube_add(size=1, location=(x, -z, y))
    part = bpy.context.object
    part.name = name
    part.dimensions = (length, width, height)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    mod = part.modifiers.new("Fillet", "BEVEL")
    mod.width = bevel
    mod.segments = 3
    bpy.ops.object.modifier_apply(modifier=mod.name)


def export(name):
    lines = []
    index = 1
    for obj in bpy.context.scene.objects:
        mesh = obj.data
        for v in mesh.vertices:
            x, y, z = obj.matrix_world @ v.co
            lines.append(f"v {x:.6f} {z:.6f} {-y:.6f}")
        mesh.calc_loop_triangles()
        for tri in mesh.loop_triangles:
            lines.append("f " + " ".join(str(i + index) for i in tri.vertices))
        index += len(mesh.vertices)
    (assets / (name + ".obj")).write_text("\n".join(lines) + "\n")
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete()


bpy.ops.wm.read_factory_settings(use_empty=True)
for side in (-1, 1):
    beam("Roof rail", 0, 0, side * 0.245, 1.36, 0.078, 0.048, 0.008)
    beam("Edge", 0, 0.025, side * 0.411, 1.87, 0.028, 0.05, 0.006)
    for pos in (-0.57, 0, 0.57):
        beam("Crossmember", pos, 0.021, side * 0.194, 0.068, 0.036, 0.388, 0.005)
    for pos in (-0.58, 0.58):
        beam("Clamp", pos, -0.024, side * 0.245, 0.192, 0.03, 0.082, 0.004)
export("roof")
