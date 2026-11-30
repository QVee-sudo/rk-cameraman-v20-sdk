import os
import unittest

import numpy as np

from rk_cameraman_sim import Simulation


@unittest.skipUnless(os.getenv("V20_TEST_RGBD") == "1", "Run with V20_TEST_RGBD=1 and an OpenGL backend")
class CameraTests(unittest.TestCase):
    def test_rgbd_geometry_and_sampling_clock(self):
        with Simulation(world="follow_room") as sim:
            observation = sim.step()
            first = sim.read_rgbd()
            self.assertEqual(first.time_s, observation.time_s)
            self.assertEqual(first.rgb.shape, (240, 320, 3))
            self.assertEqual(first.depth_m.shape, (240, 320))
            self.assertTrue(np.isfinite(first.depth_m).all())
            self.assertGreater(float(first.depth_m.min()), 0.)
            self.assertEqual(first.base_from_optical.shape, (4, 4))
            self.assertTrue(np.allclose(first.base_from_optical[:3, 3], [.108, 0., .1705], atol=.006))
            for _ in range(7):
                sim.step()
            self.assertIs(sim.read_rgbd(), first)
            sim.step()
            self.assertGreater(sim.read_rgbd().time_s, first.time_s)
            sim.reset()
            self.assertEqual(sim.read_rgbd().time_s, 0.)


if __name__ == "__main__":
    unittest.main()
