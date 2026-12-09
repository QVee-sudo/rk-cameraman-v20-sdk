import math
import unittest

import numpy as np

from rk_cameraman_nav2.local_path_guide import Grid, local_guide
from rk_cameraman_nav2.velocity_safety import (
    State, braking_clearance, braking_distance_m, filter_velocity, observed_forward_clearance, speed_for_clearance,
)


class DynamicStopTests(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(np.zeros((200, 200), dtype=np.int16), (-5., -5.), .05)

    def mark(self, x, y, cost=100):
        self.grid.costs[tuple(self.grid.indices((x, y)))] = cost

    def test_speed_cap_inverts_the_rated_braking_table(self):
        for speed in (.40, 1., 1.3, 1.45, 2., 3.):
            self.assertAlmostEqual(speed_for_clearance(braking_distance_m(speed)), speed)
        self.assertLess(braking_distance_m(.50), 1.60)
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

    def test_translation_checks_occupied_cells_beyond_native_inflation(self):
        self.mark(.41, .32, cost=99)
        self.mark(.41, .52)
        motion = ((0., 0.), 0., (0., 0., 0.), (1., .14), 1.)
        self.assertFalse(braking_clearance(self.grid, *motion)[-1])
        self.mark(.41, .32)
        self.assertTrue(braking_clearance(self.grid, *motion)[-1])

    def test_guide_anchors_beside_an_inflated_obstacle(self):
        for y in np.arange(-.25, .65, .05):
            self.mark(.472, y, cost=99)
            self.mark(.622, y)
        path = ((0., 0.), (0., 2.))
        self.assertEqual(local_guide(self.grid, path, (0., 0.), clearance=.50)[0], "REFERENCE_CLEAR")
        self.mark(.472, .01)
        self.assertEqual(local_guide(self.grid, path, (0., 0.), clearance=.50)[0], "PATH_BLOCKED")

    def test_rotation_uses_the_swept_radius_on_occupied_cells(self):
        self.mark(.02, .30, cost=99)
        self.mark(.02, .50)
        motion = ((0., 0.), 0., (0., 0., 0.), (0., .35), 1.)
        self.assertFalse(braking_clearance(self.grid, *motion)[-1])
        self.mark(.02, .30)
        self.assertTrue(braking_clearance(self.grid, *motion)[-1])

    def test_turning_checks_the_arc_instead_of_the_current_heading(self):
        self.mark(1.25, .85)
        self.assertGreater(observed_forward_clearance(self.grid, (0., 0.), 0., 2.8), 2.7)
        self.assertLess(observed_forward_clearance(self.grid, (0., 0.), 0., 2.8, .65), 2.)

    def test_turn_may_continue_when_the_box_is_beside_the_arc(self):
        self.mark(1.25, -.30)
        straight = braking_clearance(self.grid, (0., 0.), 0., (0., 0., 0.), (.74, 0.), .80)
        turning = braking_clearance(self.grid, (0., 0.), 0., (0., 0., 0.), (.74, .35), .80)
        self.assertLess(straight[1], turning[1])
        self.assertGreaterEqual(turning[1], .74)

    def test_in_place_rotation_ignores_far_box_and_detects_near_side(self):
        self.mark(1.325, -.571)
        result = braking_clearance(self.grid, (0., 0.), 0., (0., 0., -.35), (0., -.35), .80,
                                   alignment=True)
        self.assertEqual(result[1], .80)
        self.assertFalse(result[-1])
        self.mark(.02, -.30)
        result = braking_clearance(self.grid, (0., 0.), 0., (0., 0., -.35), (0., -.35), .80,
                                   alignment=True)
        self.assertTrue(result[-1])

    def test_zero_command_still_checks_measured_forward_motion(self):
        self.mark(1.20, 0.)
        result = braking_clearance(self.grid, (0., 0.), 0., (.75, 0., 0.), (0., 0.), .80,
                                   alignment=True)
        self.assertAlmostEqual(result[2], braking_distance_m(.75))
        self.assertTrue(result[-1])

    def test_zero_command_still_checks_measured_rotation(self):
        self.mark(0., -.30)
        result = braking_clearance(self.grid, (0., 0.), 0., (0., 0., .35), (0., 0.), .80)
        self.assertTrue(result[-1])

    def test_fast_braking_can_straighten_even_when_odom_and_command_turn(self):
        # V3 running_yaw_035-r00，停车后偏航先衰减，碰撞点落在初始圆弧内侧。
        self.mark(3.1774, -.06236)
        result = braking_clearance(self.grid, (0., 0.), 0., (3.0006, 0., .35004), (3., .35), 3.)
        self.assertTrue(result[-1])

    def test_margin_after_braking_does_not_keep_turning_around_a_small_circle(self):
        self.mark(-.75, .05)
        result = braking_clearance(self.grid, (0., 0.), 0., (.04, 0., .35), (0., .35), .80, alignment=True)
        self.assertFalse(result[-1])

    def test_rotation_requires_a_current_pose_inside_the_map(self):
        for pose in ((5.10, 0.), (4.90, 0.)):
            self.assertTrue(braking_clearance(self.grid, pose, 0., (0., 0., 0.), (0., .35), .8)[-1])
        self.mark(0., 0., cost=-1)
        self.assertTrue(braking_clearance(self.grid, (0., 0.), 0., (0., 0., 0.), (0., .35), .8)[-1])

    def test_rotation_checks_unknown_inside_the_actual_direction_of_sweep(self):
        grid = Grid(np.zeros((120, 120), dtype=np.int16), (-.6, -.6), .01)
        grid.costs[tuple(grid.indices((.205, .245)))] = -1
        for yaw_rate, blocked in ((.35, True), (-.35, False)):
            result = braking_clearance(grid, (0., 0.), 0., (0., 0., 0.), (0., yaw_rate), .8)
            self.assertEqual(result[-1], blocked)

    def test_curved_guard_rejects_an_older_filtered_command_with_another_curvature(self):
        raw = (1.30, .35)
        self.assertEqual(filter_velocity(State.READY, (1.30, 0.), raw, raw), (0., 0.))
        self.assertEqual(filter_velocity(State.READY, raw, raw, raw), raw)
        self.assertEqual(filter_velocity(State.READY, (0., 0.), raw, raw), (0., 0.))

    def test_unknown_cells_reduce_the_braking_speed_on_the_arc(self):
        self.grid.costs[:, 126:] = -1
        result = braking_clearance(self.grid, (0., 0.), 0., (.30, 0., 0.), (.80, 0.), .80)
        self.assertGreater(result[1], .30)
        self.assertLess(result[1], .80)


if __name__ == "__main__":
    unittest.main()
