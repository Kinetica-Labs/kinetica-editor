"""The Collada reader that comes with the editor (plugins/io_formats, collada.py): a small .dae made here - a cube 2 cm a side,
written y up in centimetres, its quads as a polylist, placed by a node's translate and coloured by its material - is read
to metres, z up as RViz and Gazebo stand it; then a URDF link whose visual is that .dae comes in as a mesh shape, not
as the collision box. The second needs build/kinetica-core.

    cd tools && python3 -m unittest test_collada
"""
import importlib.util
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FORMATS = os.path.join(ROOT, "plugins", "io_formats")
sys.path.insert(0, os.path.join(ROOT, "clients", "python"))
sys.path.insert(0, FORMATS)
import kinetica as ke  # noqa: E402
from kinetica.core import find_core  # noqa: E402


def module(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(FORMATS, name + ".py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def cube_dae(path):
    """A cube from -1 to 1 cm on each axis as six quads (a polylist), its node moved 10 cm up (y, the file's up), green."""
    corners = [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"""<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="centimeter" meter="0.01"/><up_axis>Y_UP</up_axis></asset>
  <library_effects><effect id="green-fx"><profile_COMMON><technique sid="t"><lambert>
    <diffuse><color>0 0.5 0 1</color></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="green"><instance_effect url="#green-fx"/></material></library_materials>
  <library_geometries><geometry id="box"><mesh>
    <source id="box-p"><float_array id="box-a" count="24">{' '.join(f'{v}' for c in corners for v in c)}</float_array>
      <technique_common><accessor source="#box-a" count="8" stride="3"/></technique_common></source>
    <vertices id="box-v"><input semantic="POSITION" source="#box-p"/></vertices>
    <polylist material="m" count="6"><input semantic="VERTEX" source="#box-v" offset="0"/>
      <vcount>4 4 4 4 4 4</vcount><p>{' '.join(str(i) for q in quads for i in q)}</p></polylist>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="s"><node id="n"><translate>0 10 0</translate>
    <instance_geometry url="#box"><bind_material><technique_common>
      <instance_material symbol="m" target="#green"/></technique_common></bind_material></instance_geometry>
  </node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
""")


class Collada(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        os.environ["XDG_CACHE_HOME"] = os.path.join(self.folder.name, "cache")
        os.environ["XDG_DATA_HOME"] = os.path.join(self.folder.name, "data")
        self.dae = os.path.join(self.folder.name, "box.dae")
        cube_dae(self.dae)

    def tearDown(self):
        self.folder.cleanup()

    def test_quads_in_metres_z_up_with_their_colour(self):
        tris = module("collada").triangles(self.dae)
        points = [p for corners, _ in tris for p in corners]
        lo = [round(min(p[k] for p in points), 6) for k in range(3)]
        hi = [round(max(p[k] for p in points), 6) for k in range(3)]
        self.assertEqual(len(tris), 12)                     # six quads, two triangles each
        self.assertEqual(lo, [-0.01, -0.01, 0.09])          # the file's up (y, 10 cm) is z now; its z is -y
        self.assertEqual(hi, [0.01, 0.01, 0.11])
        self.assertEqual({c for _, c in tris}, {(0.0, 0.5, 0.0)})

    def test_the_obj_is_written_once(self):
        c = module("collada")
        first = c.read(self.dae)
        stamp = os.stat(first).st_mtime_ns
        self.assertEqual(c.read(self.dae), first)
        self.assertEqual(os.stat(first).st_mtime_ns, stamp)  # read again, not written again
        if not os.environ.get("APPDATA") and not os.path.isdir(os.path.expanduser("~/Library/Application Support")):
            # the program's data, not a cache: a scene names the OBJ by this path, and a cleaned cache once took a robot's meshes
            self.assertTrue(first.startswith(os.path.join(self.folder.name, "data", "Kinetica", "Kinetica", "collada")), first)
        with open(first, encoding="utf-8") as f:
            self.assertEqual(sum(1 for line in f if line.startswith("f ")), 12)

    def test_a_urdf_link_drawn_by_its_dae(self):
        try:
            find_core()
        except FileNotFoundError:
            self.skipTest("needs build/kinetica-core")
        urdf = os.path.join(self.folder.name, "box.urdf")
        with open(urdf, "w", encoding="utf-8") as f:
            f.write("""<robot name="r"><link name="base">
  <visual><geometry><mesh filename="box.dae"/></geometry></visual>
  <collision><geometry><box size="0.5 0.5 0.5"/></geometry></collision>
  <inertial><mass value="1"/></inertial></link></robot>""")
        with ke.Scene() as scene:
            answer = module("urdf").load(scene, urdf)
            text = scene.ed.scene_get()["text"]
        shape = next(line for line in text.splitlines() if line.strip().startswith("shape") and "plane" not in line)  # not the floor
        self.assertIn("mesh", shape, answer)
        self.assertTrue(re.search(r'file "[^"]+\.obj"', shape), shape)   # the visual, not the 0.5 m collision box
        self.assertNotIn("0.5 0.5 0.5", shape)


if __name__ == "__main__":
    unittest.main()
