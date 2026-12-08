import math
import unittest

from rk_cameraman_visual_follow.follow_intent import (
    FollowIntentController, FollowIntentSettings, FollowMode,
)


IMAGE = (320, 240)
K = (190., 190., 160., 120.)
OPTICAL_TO_BODY = ((0., 0., 1.), (-1., 0., 0.), (0., -1., 0.))


def box(height_fraction, u=160.):
    half = height_fraction*IMAGE[1]/2
    return (u-12., 120.-half, u+12., 120.+half)


def observe(controller, time_s, height=.30, u=160., rotation=OPTICAL_TO_BODY):
    return controller.update(time_s, box(height, u), IMAGE, K, rotation)


class FollowIntentTests(unittest.TestCase):
    def test_gimbal_feedback_and_optical_pixel_sign(self):
        tracker = FollowIntentController()
        observe(tracker, 0., u=140.)
        left = observe(tracker, .2, u=140.)
        self.assertGreater(left.bearing_rad, 0.)
        self.assertGreater(left.yaw_rate_rad_s, 0.)
        tracker.reset()
        angle = .25
        pitched_yawed_camera = ((math.sin(angle), 0., math.cos(angle)),
                                (-math.cos(angle), 0., math.sin(angle)), (0., -1., 0.))
        observe(tracker, 0., rotation=pitched_yawed_camera)
        turned = observe(tracker, .2, rotation=pitched_yawed_camera)
        self.assertAlmostEqual(turned.bearing_rad, .25)
        self.assertGreater(turned.yaw_rate_rad_s, 0.)

    def test_small_image_scale_can_request_one_meter_per_second(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.))
        self.assertEqual(observe(tracker, 0., .15).reason, "ACQUIRING")
        output = observe(tracker, .2, .15)
        self.assertIs(output.mode, FollowMode.FOLLOW)
        self.assertEqual(output.speed_m_s, 1.)
        self.assertAlmostEqual(output.height_fraction, .15)
        self.assertAlmostEqual(output.filtered_height_fraction, .15)

    def test_close_box_holds_then_releases_without_reverse(self):
        tracker = FollowIntentController(FollowIntentSettings(filter_tau_s=.001))
        observe(tracker, 0., .60)
        near = observe(tracker, .2, .60)
        self.assertIs(near.mode, FollowMode.STOP)
        self.assertEqual((near.speed_m_s, near.yaw_rate_rad_s), (0., 0.))
        desired = tracker.settings.target_height_fraction
        self.assertIs(observe(tracker, .4, desired*math.exp(-.05)).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .6, desired*math.exp(-.15)).mode, FollowMode.FOLLOW)
        self.assertIs(observe(tracker, .8, desired*math.exp(-.05)).mode, FollowMode.FOLLOW)
        self.assertIs(observe(tracker, 1., desired).mode, FollowMode.STOP)

    def test_crop_and_target_loss_stop_immediately_and_reacquire_twice(self):
        tracker = FollowIntentController()
        observe(tracker, .2)
        self.assertIs(observe(tracker, .4).mode, FollowMode.FOLLOW)
        self.assertIs(tracker.update(.6, None).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .8).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .8).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, 1.).mode, FollowMode.FOLLOW)
        clipped = tracker.update(1.2, (142., 0., 178., 150.), IMAGE, K, OPTICAL_TO_BODY)
        self.assertIs(clipped.mode, FollowMode.STOP)
        self.assertEqual(clipped.reason, "BOX_CLIPPED")

    def test_turn_only_expresses_direction_but_does_not_ask_for_forward_motion(self):
        tracker = FollowIntentController(FollowIntentSettings(turn_only_rad=.42, bearing_hysteresis_rad=.05))
        observe(tracker, .2, u=300.)
        result = observe(tracker, .4, u=300.)
        self.assertIs(result.mode, FollowMode.TURN_ONLY)
        self.assertEqual(result.speed_m_s, 0.)
        self.assertAlmostEqual(result.yaw_rate_rad_s, -.35)

    def test_timeout_and_clock_rewind_restart_acquisition(self):
        tracker = FollowIntentController()
        observe(tracker, .2)
        self.assertIs(observe(tracker, .4).mode, FollowMode.FOLLOW)
        self.assertIs(observe(tracker, 1.2).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, 1.4).mode, FollowMode.FOLLOW)
        self.assertIs(observe(tracker, .2).mode, FollowMode.STOP)

    def test_nearer_detection_smoothly_reduces_requested_speed(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.30, approach_stop_s=0.))
        observe(tracker, 0., .25)
        speed = observe(tracker, .2, .25).speed_m_s
        next_intent = observe(tracker, .4, .40)
        self.assertLess(next_intent.speed_m_s, speed)
        self.assertGreater(next_intent.speed_m_s, 0.)
        self.assertLess(next_intent.filtered_height_fraction, next_intent.height_fraction)

    def test_scale_integrator_builds_forward_intent_and_clears_on_loss(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3, size_integral_gain_m_s2=1.8))
        observe(tracker, 0., .40)
        first = observe(tracker, .2, .40).speed_m_s
        for tick in range(2, 8):
            continued = observe(tracker, .2*tick, .40).speed_m_s
        self.assertGreater(continued, first+.1)
        self.assertEqual(tracker.update(1.6, None).speed_m_s, 0.)
        self.assertEqual(observe(tracker, 1.8, .40).speed_m_s, 0.)
        self.assertAlmostEqual(observe(tracker, 2., .40).speed_m_s, first)

    def test_scale_hold_releases_integral_and_excess_cap_cannot_accumulate(self):
        tracker = FollowIntentController(FollowIntentSettings(
            max_speed_m_s=.6, filter_tau_s=.001, size_integral_gain_m_s2=2.8, approach_stop_s=0.))
        observe(tracker, 0., .2)
        for tick in range(1, 12):
            self.assertAlmostEqual(observe(tracker, .2*tick, .2).speed_m_s, .6)
        slight = observe(tracker, 2.4, .42).speed_m_s
        self.assertLess(slight, .4)
        self.assertIs(observe(tracker, 2.6, .50).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, 2.8, .44).mode, FollowMode.STOP)

    def test_growth_rate_reduces_speed_before_reaching_the_desired_scale(self):
        slow_on_close = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3, closing_gain_s=.8, approach_stop_s=0.))
        proportional = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3, closing_gain_s=0., approach_stop_s=0.))
        for time in (0., .2, .4):
            self.assertAlmostEqual(observe(slow_on_close, time, .35).speed_m_s,
                                   observe(proportional, time, .35).speed_m_s)
        self.assertLess(observe(slow_on_close, .6, .40).speed_m_s,
                        observe(proportional, .6, .40).speed_m_s)

    def test_fast_visual_approach_retracts_path_before_the_box_reaches_target(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3, filter_tau_s=.1))
        observe(tracker, 0., .33)
        self.assertIs(observe(tracker, .2, .33).mode, FollowMode.FOLLOW)
        self.assertEqual(observe(tracker, .4, .415).reason, "SCALE_APPROACH_STOP")
        self.assertEqual(observe(tracker, .6, .45).speed_m_s, 0.)
