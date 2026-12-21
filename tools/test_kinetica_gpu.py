"""Compare published robot states on the mass solver's host and CUDA backends."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "clients/python"))
import kinetica as ke


@unittest.skipUnless(os.environ.get("KE_KP_GPU_TEST") == "1", "requires a CUDA build and a real GPU")
class KineticaGpuTest(unittest.TestCase):
    def run_robot(self, host):
        # Each core process selects its driver once. Use the scene's original Auto cylinders.
        with patch.dict(os.environ):
            if host:
                os.environ["KP_DEVICE"] = "cpu"
            else:
                os.environ.pop("KP_DEVICE", None)
            with ke.Scene() as scene:
                ed = scene.ed
                ed.scene_open(file=str(ROOT / "examples/scenes/depz/depz_stereo_brain.kscene"))
                ed.world_set(line="physics", key="engine", values=["kinetica-physics"])
                ed.world_set(line="physics", key="gpu", values=[1])
                for joint in (76, 77):
                    ed.scene_set(id=joint, line="drive rx", key="velocity", values=[2])
                samples = []
                for frames in (1, 9, 20):
                    ed.sim_step(frames=frames, state=False)
                    state = ed.sim_state()
                    if host:
                        self.assertEqual(state["engine"], "kinetica-physics (mass CPU)")
                    else:
                        self.assertTrue(state["engine"].startswith("kinetica-physics (GPU: "), state["engine"])
                    bodies = {s["id"]: s for s in state["shapes"] if s["id"] in (73, 74, 75)}
                    self.assertEqual(set(bodies), {73, 74, 75})
                    samples.append(bodies)
                self.assertGreater(abs(samples[-1][74]["position"][0]), 0.05)
                self.assertGreater(samples[-1][73]["position"][1], 0.5)
                return samples

    def test_motorized_auto_cylinders(self):
        self.assertEqual(self.run_robot(True), self.run_robot(False))


if __name__ == "__main__":
    unittest.main()
