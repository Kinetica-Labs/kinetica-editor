"""tools/ke_run.py on a scene of its own in a hidden editor: a box falls to the floor - stepped, the run reaches the point
over the floor and touches nothing it was told to watch; a point it never reaches is a failure with its time."""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ke_editor import hidden  # noqa: E402
from ke_run import run  # noqa: E402


class KeRun(unittest.TestCase):
    def test_a_falling_box_reaches_the_floor_and_a_far_point_is_never_reached(self):
        with tempfile.TemporaryDirectory() as folder, hidden() as ed:
            ed.scene_add(shape="box", role="rigid", position=[0, 2, 0], name="Ящик")
            ed.scene_add(shape="box", position=[3, 0.25, 0], size=[0.5, 0.5, 0.5], fixed=True, name="Стена")
            scene = os.path.join(folder, "fall.kscene")
            ed.scene_save(file=scene)
            out = run(ed, scene, "Ящик", [0, 0.2, 0], radius=0.15, seconds=5, touch=["Стена"], step=True)
            self.assertTrue(out["reached"], out)
            self.assertLess(out["time"], 2.0, out)
            self.assertEqual(out["touched"], [])
            far = run(ed, scene, "Ящик", [5, 5, 5], seconds=2, step=True)
            self.assertFalse(far["reached"], far)
            self.assertGreaterEqual(far["time"], 2.0, far)


if __name__ == "__main__":
    unittest.main()
