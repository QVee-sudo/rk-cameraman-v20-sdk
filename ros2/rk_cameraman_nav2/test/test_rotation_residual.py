import unittest

import numpy as np

from rk_cameraman_nav2.local_path_guide import Grid
from rk_cameraman_nav2.velocity_safety import braking_clearance, uses_rotation_zone


class RotationResidualTests(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(np.zeros((200, 200), dtype=np.int16), (-1., -1.), .01)

    def test_rotation_with_small_drift_uses_its_own_observed_footprint(self):
        self.grid.costs[:, 154:] = -1
        result = braking_clearance(self.grid, (0., 0.), 0., (.035, 0., 0.), (0., -.525), 1.45)
        self.assertFalse(result[-1])
        self.assertFalse(uses_rotation_zone((0., -.525), .035))

    def test_small_drift_cannot_translate_rotating_footprint_into_an_obstacle(self):
        self.grid.costs[tuple(self.grid.indices((.38, 0.)))] = 100
        self.assertFalse(braking_clearance(self.grid, (0., 0.), 0., (0., 0., 0.), (0., .35), 1.45)[-1])
        self.assertTrue(braking_clearance(self.grid, (0., 0.), 0., (.045, 0., 0.), (0., .35), 1.45)[-1])

    def test_small_drift_does_not_allow_entry_into_unknown_swept_cells(self):
        self.grid.costs[tuple(self.grid.indices((.26, .19)))] = -1
        self.assertTrue(braking_clearance(self.grid, (0., 0.), 0., (.045, 0., 0.), (0., .35), 1.45)[-1])

    def test_small_drift_checks_the_unknown_cell_edge(self):
        grid = Grid(np.zeros((21, 21), dtype=np.int16), (-1.05, -1.05), .10)
        grid.costs[tuple(grid.indices((0., .30)))] = -1
        self.assertTrue(braking_clearance(grid, (0., 0.), 0., (.035, 0., 0.), (0., .05), 3.)[-1])

    def test_rolling_alignment_keeps_the_translational_envelope(self):
        self.grid.costs[:, 154:] = -1
        self.assertTrue(braking_clearance(self.grid, (0., 0.), 0., (.15, 0., 0.), (0., .35), 1.45)[-1])
