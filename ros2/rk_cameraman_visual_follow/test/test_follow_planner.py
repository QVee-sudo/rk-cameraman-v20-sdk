import unittest

import numpy as np

from rk_cameraman_nav2.local_path_guide import Grid
from rk_cameraman_visual_follow.follow_intent import FollowIntent, FollowMode
from rk_cameraman_visual_follow.follow_planner import FollowPlanner


class FollowPlannerTests(unittest.TestCase):
    def setUp(self):
        self.costs = np.zeros((60, 100), dtype=np.int16)
        self.grid = Grid(self.costs, (-2., -3.), .1)
        self.pose = (0., 0., 0.)
        self.forward = FollowIntent(FollowMode.FOLLOW, 1.)
        self.planner = FollowPlanner(clearance=.72)

    def test_clear_path_retains_visual_reference(self):
        status, path = self.planner.plan(self.pose, self.forward, self.grid)
        self.assertEqual(status, "REFERENCE_CLEAR")
        self.assertGreater(path[-1][0], 1.)
        self.assertTrue(all(y == 0. for _, y, _ in path))

    def test_centering_in_passage_does_not_choose_a_side_for_next_obstacle(self):
        self.costs[:24, 30:40] = self.costs[36:, 30:40] = 100
        status, _ = self.planner.plan(self.pose, self.forward, self.grid)
        self.assertEqual(status, "PASSAGE")
        self.assertEqual(self.planner.side, 0.)

    def test_visible_box_changes_geometry_before_dwb(self):
        self.costs[27:33, 36:42] = 100
        _, align = self.planner.plan(self.pose, self.forward, self.grid)
        status, path = self.planner.plan(align[-1], self.forward, self.grid)
        self.assertIn(status, {"DETOUR", "DETOUR_VISIBLE", "REFERENCE_CLEAR"})
        self.assertEqual(path[0][:2], self.pose[:2])
        self.assertGreater(max(abs(y) for _, y, _ in path), .50)

    def test_detour_with_large_heading_change_aligns_before_driving(self):
        self.costs[27:33, 36:42] = 100
        status, path = self.planner.plan(self.pose, self.forward, self.grid)
        self.assertEqual(status, "DETOUR_ALIGNMENT")
        self.assertEqual(path[0][:2], path[1][:2])
        self.assertGreater(abs(path[1][2]), .24)

    def test_alignment_preserves_target_view(self):
        self.costs[27:33, 36:42] = 100
        intent = FollowIntent(FollowMode.FOLLOW, 1., bearing_rad=.02)
        status, path = self.planner.plan(self.pose, intent, self.grid)
        self.assertEqual(status, "DETOUR_ALIGNMENT")
        self.assertLessEqual(abs(path[1][2]-intent.bearing_rad), .22)

    def test_invalid_or_blocked_grid_revokes_motion(self):
        self.assertEqual(self.planner.plan(self.pose, self.forward, None), ("MAP_UNAVAILABLE", ()))
        self.costs[:, 25:32] = 100
        self.assertEqual(self.planner.plan(self.pose, self.forward, self.grid), ("PATH_BLOCKED", ()))

    def test_turn_in_place_keeps_distinct_dwb_alignment_geometry(self):
        align = FollowIntent(FollowMode.TURN_ONLY, 0., .35, .28)
        status, path = self.planner.plan(self.pose, align, self.grid)
        self.assertEqual(status, "VISUAL_ALIGNMENT")
        self.assertEqual(path, (self.pose, (0., 0., .28)))
