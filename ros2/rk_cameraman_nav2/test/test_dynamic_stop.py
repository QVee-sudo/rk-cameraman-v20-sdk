import math
import unittest

import numpy as np

from rk_cameraman_nav2.local_path_guide import Grid, local_guide
from rk_cameraman_nav2.velocity_safety import (
    State, braking_clearance, braking_distance_m, command_limits, filter_velocity, observed_forward_clearance,
    motion_yaw_limit, planning_speed_cap, speed_for_clearance,
    uses_rotation_zone,
)


class DynamicStopTests(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(np.zeros((200, 200), dtype=np.int16), (-5., -5.), .05)

    def mark(self, x, y, cost=100):
        self.grid.costs[tuple(self.grid.indices((x, y)))] = cost

    def test_high_speed_stop_requires_two_distinct_clear_map_and_depth_pairs(self):
        from rk_cameraman_nav2.velocity_safety import ClearanceStopRelease

        release = ClearanceStopRelease()
        self.assertFalse(release.hold(100, 80, trigger=False, clear=True))
        self.assertTrue(release.hold(100, 80, trigger=True, clear=False))
        self.assertTrue(release.hold(100, 90, trigger=False, clear=True))
        self.assertTrue(release.hold(101, 90, trigger=False, clear=True))
        self.assertTrue(release.hold(101, 91, trigger=False, clear=True))
        self.assertTrue(release.hold(102, 90, trigger=False, clear=True))
        self.assertFalse(release.hold(102, 92, trigger=False, clear=True))

    def test_unsafe_snapshot_resets_clearance_release_confirmation(self):
        from rk_cameraman_nav2.velocity_safety import ClearanceStopRelease

        release = ClearanceStopRelease()
        self.assertTrue(release.hold(100, 80, trigger=True, clear=False))
        self.assertTrue(release.hold(101, 91, trigger=False, clear=True))
        self.assertTrue(release.hold(102, 92, trigger=False, clear=False))
        self.assertTrue(release.hold(103, 93, trigger=False, clear=True))
        self.assertTrue(release.hold(103, 94, trigger=False, clear=True))
        self.assertFalse(release.hold(104, 95, trigger=False, clear=True))

    def test_speed_cap_inverts_the_rated_braking_table(self):
        for speed in (.40, 1., 1.3, 1.45, 2., 3.):
            self.assertAlmostEqual(speed_for_clearance(braking_distance_m(speed)), speed)
        self.assertLess(braking_distance_m(.50), 1.60)
        self.assertEqual(speed_for_clearance(.55), 0.)
        self.assertEqual(speed_for_clearance(math.nan), 0.)

    def test_alignment_uses_full_residual_stop_table_and_guards_overspeed(self):
        # 切入原地对正的余动仍用协调器整表，普通平移由 DWB 插件测试。
        costs = np.zeros((220, 220), dtype=np.int16)
        grid = Grid(costs, (-11., -11.), .10)
        costs[:, 180:] = -1  # 未知区距轮轴 7 m，落在新旧 3 m/s 门槛之间。
        self.assertAlmostEqual(braking_distance_m(3.), 6.85)
        self.assertEqual(speed_for_clearance(8.), 3.)
        self.assertFalse(braking_clearance(grid, (0., 0.), 0., (3., 0., 0.), (0., 0.), 3., alignment=True)[-1])
        self.assertTrue(braking_clearance(grid, (0., 0.), 0., (3.15, 0., 0.), (0., 0.), 3., alignment=True)[-1])
        costs[:, 176:] = -1
        self.assertTrue(braking_clearance(grid, (0., 0.), 0., (3., 0., 0.), (0., 0.), 3., alignment=True)[-1])

    def test_rotation_zone_requires_no_translation_in_command_and_feedback(self):
        self.assertTrue(uses_rotation_zone((0., -.35), .01))
        self.assertFalse(uses_rotation_zone((.01, -.35), .01))
        self.assertFalse(uses_rotation_zone((0., -.35), .06))
        self.assertFalse(uses_rotation_zone((0., 0.), 0.))

    def test_guided_yaw_is_bounded_by_lateral_acceleration_at_nav_speed_cap(self):
        self.assertEqual(command_limits("guided", 1.30), (1.30, .80))
        speed, yaw = command_limits("guided", 3.)
        self.assertAlmostEqual(speed*motion_yaw_limit(yaw, speed), 1.6)
        self.assertAlmostEqual(speed*motion_yaw_limit(yaw, .50, measured_speed=speed), 1.6)

    def test_planning_cap_reserves_command_feedback_delay_near_actual_speed_limit(self):
        # 人工跟随回放中，原始指令始终比 20 Hz 净空限速晚一至两拍。
        clearance = braking_distance_m(2.95)
        self.assertLessEqual(planning_speed_cap(clearance, 2.95, 2.85), 2.90)
        self.assertEqual(planning_speed_cap(clearance, 2.95, 1.85), 2.95)
        self.assertEqual(planning_speed_cap(.77, .15, .05), .15)
        self.assertLessEqual(planning_speed_cap(clearance, 2.95, 1.85, commanded_speed=2.99), 2.90)

    def test_planning_cap_keeps_a_positive_limit_for_positive_clearance_speed(self):
        self.assertGreater(planning_speed_cap(braking_distance_m(.30), .30, 3.), 0.)

    def test_preview_reaches_beyond_peak_speed_stop_envelope_on_open_map(self):
        grid = Grid(np.zeros((250, 250), dtype=np.int16), (-12.5, -12.5), .10)
        clearance, cap, _, stop = braking_clearance(grid, (0., 0.), 0., (3., 0., 0.), (3., 0.), 3.)
        self.assertFalse(stop)
        self.assertEqual(cap, 3.)
        self.assertEqual(planning_speed_cap(clearance, cap, 3.), 3.)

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
        def free():
            return observed_forward_clearance(self.grid, (0., 0.), 0., 2., .14, half_width=.38)
        self.assertGreater(free(), braking_distance_m(1.))
        self.mark(.41, .32)
        self.assertLess(free(), braking_distance_m(1.))

    def test_guide_anchors_beside_an_inflated_obstacle(self):
        for y in np.arange(-.25, .65, .05):
            self.mark(.472, y, cost=99)
            self.mark(.622, y)
        path = ((0., 0.), (0., 2.))
        self.assertEqual(local_guide(self.grid, path, (0., 0.), clearance=.50)[0], "REFERENCE_CLEAR")
        self.mark(.472, .01)
        self.assertEqual(local_guide(self.grid, path, (0., 0.), clearance=.50)[0], "CLEARANCE_EXIT")

    def test_clearance_exit_moves_away_from_the_wall_through_known_cells(self):
        self.grid.costs[:, 110] = 100
        status, path = local_guide(self.grid, ((0., 0.), (0., 2.)), (0., 0.), clearance=.72)
        self.assertEqual(status, "CLEARANCE_EXIT")
        self.assertLess(path[-1, 0], -.30)
        self.assertTrue(np.all(np.diff(path[:, 0]) <= 0.))
        self.grid.costs[:, :100] = -1
        self.assertEqual(local_guide(self.grid, ((0., 0.), (0., 2.)), (0., 0.), clearance=.72)[0], "PATH_BLOCKED")

    def test_full_detour_keeps_selected_side_when_its_corridor_is_still_usable(self):
        row1, col1 = self.grid.indices((1.8, -.25))
        row2, col2 = self.grid.indices((2.2, .25))
        self.grid.costs[row2:, col1:col2+1] = 85
        self.grid.costs[row1:row2+1, col1:col2+1] = 100
        status, detour = local_guide(self.grid, ((0., 0.), (4., 0.)), (0., 0.), side=1., clearance=.60)
        middle = detour[np.argmin(np.abs(detour[:, 0]-2.))]
        self.assertEqual(status, "DETOUR")
        self.assertGreater(middle[1], .8)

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
        def cap(curvature):
            distance = observed_forward_clearance(self.grid, (0., 0.), 0., 2., curvature, half_width=.38)
            return speed_for_clearance(distance)
        self.assertLess(cap(0.), cap(.35/.74))
        self.assertGreaterEqual(cap(.35/.74), .74)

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

    def test_moving_alignment_checks_new_turn_through_remaining_translation(self):
        self.mark(1.02, .73)
        for requested_yaw, blocked in ((.50, True), (0., False), (-.50, False)):
            result = braking_clearance(self.grid, (0., 0.), 0., (1.1, 0., 0.), (0., requested_yaw), 1.3,
                                       alignment=True)
            self.assertEqual(result[-1], blocked)

    def test_zero_command_still_checks_measured_rotation(self):
        self.mark(0., -.30)
        result = braking_clearance(self.grid, (0., 0.), 0., (0., 0., .35), (0., 0.), .80)
        self.assertTrue(result[-1])

    def test_fast_braking_can_straighten_even_when_odom_and_command_turn(self):
        # V3 running_yaw_035-r00，停车后偏航先衰减，碰撞点落在初始圆弧内侧。
        self.mark(3.1774, -.06236)
        result = braking_clearance(self.grid, (0., 0.), 0., (3.0006, 0., .35004), (0., 0.), 3., alignment=True)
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
        distance = observed_forward_clearance(self.grid, (0., 0.), 0., 2., half_width=.38)
        self.assertGreater(speed_for_clearance(distance), .30)
        self.assertLess(speed_for_clearance(distance), .80)


if __name__ == "__main__":
    unittest.main()
