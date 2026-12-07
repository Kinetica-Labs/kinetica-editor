"""The URDF reader that comes with the editor (plugins/io_formats, urdf.py), read as Gazebo reads it: a small car made
here - a box chassis, two wheels on continuous joints with ros_control's VelocityJointInterface, an IMU plugin, a
shapeless link carrying the chassis' mass, mu1 on the wheels - comes in free and standing on the floor, its wheels
velocity motors bounded by their grip with an encoder each, an IMU on the chassis, the joints under their URDF names.
The same file without its <gazebo> tags is a description for RViz: its root holds. Needs build/kinetica-core.

    cd tools && python3 -m unittest test_urdf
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

WHEEL = """<link name="{side}_wheel_link"><inertial><mass value="1"/></inertial>
  <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.1" length="0.05"/></geometry></collision></link>
<joint name="{side}_wheel" type="continuous"><parent link="base_link"/><child link="{side}_wheel_link"/>
  <origin xyz="0 {y} 0"/><axis xyz="0 1 0"/></joint>
<transmission name="{side}_t"><joint name="{side}_wheel">
  <hardwareInterface>hardware_interface/VelocityJointInterface</hardwareInterface></joint></transmission>
<gazebo reference="{side}_wheel_link"><mu1 value="1.0"/><mu2 value="1.0"/></gazebo>
"""
CAR = """<robot name="car">
<link name="base_link"><collision><geometry><box size="0.4 0.3 0.1"/></geometry></collision></link>
<link name="inertial_link"><inertial><mass value="8"/></inertial></link>
<joint name="inertial_joint" type="fixed"><parent link="base_link"/><child link="inertial_link"/></joint>
""" + WHEEL.format(side="left", y=0.2) + WHEEL.format(side="right", y=-0.2) + """
<gazebo><plugin filename="libhector_gazebo_ros_imu.so" name="imu_controller"><bodyName>base_link</bodyName></plugin></gazebo>
</robot>"""


def module(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(FORMATS, name + ".py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def blocks(text):
    """The scene's blocks by their first line: 'entity "base_link"' → its lines."""
    return {b.strip().splitlines()[0]: b for b in text.split("\nend\n") if b.strip()}


class GazeboUrdf(unittest.TestCase):
    def load(self, xml):
        try:
            find_core()
        except FileNotFoundError:
            self.skipTest("needs build/kinetica-core")
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "car.urdf")
            with open(path, "w", encoding="utf-8") as f:
                f.write(xml)
            with ke.Scene() as scene:
                module("urdf").load(scene, path)
                return blocks(scene.ed.scene_get()["text"])

    def test_a_car_for_gazebo_stands_free_and_drives_by_velocity(self):
        b = self.load(CAR)
        base, wheel = b['entity "base_link"'], b['entity "left_wheel_link"']
        self.assertIn("fixed 0", base)                                   # free: a car, not an arm's base
        self.assertIn("mass 8", base)                                    # the shapeless inertial_link's mass, lumped
        centre = float(re.search(r"position \S+ (\S+)", wheel).group(1))
        self.assertAlmostEqual(centre, 0.1, places=4)                    # on the floor: the wheel's bottom at y = 0
        self.assertIn("collider kind cylinder", wheel)                   # rolls on a cylinder, not on a hull of one
        self.assertIn("friction 1 ", wheel)                              # mu1
        joint = b['joint "left_wheel"']                                  # the URDF's name
        torque = float(re.search(r"drive rx stiffness 0 damping 0 target 0 velocity 0 force (\S+)", joint).group(1))
        self.assertAlmostEqual(torque, 1.0 * 10 * 9.81 * 0.1, places=3)  # μ M g r: Gazebo's SetVelocity, bounded by the grip
        self.assertIn('sensor "left_wheel encoder"', b)
        self.assertTrue(any("imu" in lines for lines in b.values() if lines.startswith("sensor")))

    def test_the_new_gazebos_diff_drive_drives_the_wheels_too(self):
        """Gazebo Harmonic's DiffDrive system (gz-sim-diff-drive-system) names the wheels as Classic's plugin does."""
        new = re.sub(r"<transmission.*?</transmission>", "", CAR, flags=re.S).replace("</robot>", """<gazebo>
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
  <left_joint>left_wheel</left_joint><right_joint>right_wheel</right_joint>
  <wheel_separation>0.4</wheel_separation><wheel_radius>0.1</wheel_radius></plugin></gazebo></robot>""")
        b = self.load(new)
        self.assertIn("velocity 0 force", b['joint "left_wheel"'])
        self.assertIn('sensor "right_wheel encoder"', b)

    def test_without_gazebo_tags_the_root_holds(self):
        b = self.load(re.sub(r"<gazebo>.*?</gazebo>|<gazebo reference.*?</gazebo>", "", CAR, flags=re.S))
        self.assertIn("fixed 1", b['entity "base_link"'])
        self.assertNotIn("velocity 0 force", b['joint "left_wheel"'])  # a servo holding the pose it was made in


if __name__ == "__main__":
    unittest.main()
