import math
import unittest

from rk_cameraman_visual_follow.follow_intent import FollowIntent, FollowMode
from rk_cameraman_visual_follow.reference_path import ReferencePathSettings, build_reference_path


class ReferencePathTests(unittest.TestCase):
    def test_no_position_reference_for_stop_or_turn_only(self):
        self.assertEqual(build_reference_path((2., 1., .4), FollowIntent(FollowMode.STOP)), ())
        self.assertEqual(
            build_reference_path((2., 1., .4), FollowIntent(FollowMode.TURN_ONLY, .0, .35)), ())

    def test_straight_path_has_a_plan_horizon_even_at_low_speed(self):
        path = build_reference_path((1., 2., math.pi/2), FollowIntent(FollowMode.FOLLOW, .10))
        self.assertGreater(len(path), 2)
        self.assertEqual(path[0], (1., 2., math.pi/2))
        self.assertGreater(path[-1][1]-path[0][1], .6)
        self.assertTrue(all(abs(x-1.) < 1e-10 and yaw == math.pi/2 for x, _, yaw in path))

    def test_signed_arc_respects_humble_relative_angular_limit(self):
        settings = ReferencePathSettings()
        for sign in (-1., 1.):
            intent = FollowIntent(FollowMode.FOLLOW, .15, sign*.35)
            path = build_reference_path((0., 0., 0.), intent, settings)
            for first, second in zip(path, path[1:]):
                travel = math.dist(first[:2], second[:2])
                angle = math.remainder(second[2]-first[2], math.tau)
                self.assertGreater(angle*sign, 0.)
                self.assertLessEqual(abs(angle)/travel, .35/1.30+1e-4)
            self.assertGreater(sign*path[-1][1], 0.)

    def test_path_horizon_is_independent_of_transport_and_capped(self):
        settings = ReferencePathSettings(horizon_s=2., max_length_m=1.8)
        self.assertAlmostEqual(build_reference_path((0., 0., 0.), FollowIntent(FollowMode.FOLLOW, .6),
                                                    settings)[-1][0], 1.2)
        self.assertAlmostEqual(build_reference_path((0., 0., 0.), FollowIntent(FollowMode.FOLLOW, 1.3),
                                                    settings)[-1][0], 1.8)
        self.assertEqual(build_reference_path((0., 0., 0.), FollowIntent(FollowMode.FOLLOW, -.2)), ())

    def test_default_path_outlasts_prediction_between_reference_replacements(self):
        speed = 1.0
        path = build_reference_path((0., 0., 0.), FollowIntent(FollowMode.FOLLOW, speed, height_fraction=.30))
        self.assertGreaterEqual(path[-1][0], speed*1.7+.55)
        self.assertLessEqual(path[-1][0], 2.85)

    def test_longer_preview_is_held_back_when_the_visual_target_is_large(self):
        far = FollowIntent(FollowMode.FOLLOW, 1.3, height_fraction=.30)
        near = FollowIntent(FollowMode.FOLLOW, 1.3, height_fraction=.44)
        far_path = build_reference_path((0., 0., 0.), far)
        near_path = build_reference_path((0., 0., 0.), near)
        self.assertGreaterEqual(far_path[-1][0]-near_path[-1][0], .45)
        self.assertLessEqual(near_path[-1][0], 2.05)
