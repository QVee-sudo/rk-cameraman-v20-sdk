import math
import unittest

import numpy as np

from rk_cameraman_nav2.local_path_guide import Grid
from rk_cameraman_nav2.velocity_safety import dynamic_front_stop_m, observed_forward_clearance, speed_for_clearance


class DynamicStopTests(unittest.TestCase):
    def test_speed_cap_inverts_the_rated_braking_table(self):
        for speed in (.40, 1., 1.3, 1.45, 2., 3.):
            self.assertAlmostEqual(speed_for_clearance(dynamic_front_stop_m(speed)), speed)
        self.assertLess(dynamic_front_stop_m(.50), 1.60)
        self.assertEqual(speed_for_clearance(.55), 0.)
        self.assertEqual(speed_for_clearance(math.nan), 0.)

    def test_observed_corridor_halts_at_the_first_unknown_cell(self):
        costs = np.zeros((100, 100), dtype=np.int16)
        costs[:, 50:] = -1
        grid = Grid(costs, (-1., -5.), .1)
        clearance = observed_forward_clearance(grid, (0., 0.), 0., 8.)
        self.assertLessEqual(clearance, 4.)
        self.assertGreater(clearance, 3.8)
        self.assertLess(speed_for_clearance(clearance), 2.)

    def test_map_edge_and_nearby_obstacle_are_not_free(self):
        costs = np.zeros((100, 50), dtype=np.int16)
        grid = Grid(costs, (-1., -5.), .1)
        self.assertLessEqual(observed_forward_clearance(grid, (0., 0.), 0., 8.), 4.)
        costs[55, 30] = 100
        self.assertLessEqual(observed_forward_clearance(grid, (0., 0.), 0., 8.), 2.1)
        self.assertGreater(observed_forward_clearance(grid, (0., 0.), math.pi/2, 4.), 3.85)


if __name__ == "__main__":
    unittest.main()
