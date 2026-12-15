import math
import unittest

from rk_cameraman_follow.planning.follow_intent import (
    FollowIntentController,
    FollowIntentSettings,
    FollowMode,
    bearing_from_box,
)

IMAGE = (320, 240)
K = (190., 190., 160., 120.)
OPTICAL_TO_BODY = ((0., 0., 1.), (-1., 0., 0.), (0., -1., 0.))


def box(height_fraction, u=160., *, aspect=.2434):
    half = height_fraction*IMAGE[1]/2
    half_width = height_fraction*aspect*IMAGE[0]/2
    return (u-half_width, 120.-half, u+half_width, 120.+half)


def observe(controller, time_s, height=.30, u=160., rotation=OPTICAL_TO_BODY):
    detection = box(height, u)
    return controller.update(time_s, detection, IMAGE, bearing_from_box(detection, K, rotation))


def observe_side(controller, time_s, camera_angle, gimbal_yaw, height=.50):
    rotation = ((math.sin(camera_angle), 0., math.cos(camera_angle)),
                (-math.cos(camera_angle), 0., math.sin(camera_angle)), (0., -1., 0.))
    detection = box(height)
    return controller.update(time_s, detection, IMAGE, bearing_from_box(detection, K, rotation),
                             gimbal_yaw_rad=gimbal_yaw)


class FollowIntentTests(unittest.TestCase):
    def test_short_gap_does_not_accelerate_and_sustained_loss_requires_three_new_frames(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=2., loss_grace_s=.20,
                                                              confirmation_frames=3))
        self.assertIs(observe(tracker, 0., .28).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .1, .28).mode, FollowMode.STOP)
        following = observe(tracker, .2, .27)
        self.assertGreater(following.speed_m_s, 0.)
        gap = tracker.update(.3, None)
        self.assertEqual(gap.reason, "TARGET_GAP")
        self.assertLessEqual(gap.speed_m_s, following.speed_m_s)
        self.assertIs(tracker.update(.41, None).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .5, .20).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .6, .20).mode, FollowMode.STOP)
        self.assertIs(observe(tracker, .7, .20).mode, FollowMode.FOLLOW)

    def test_clipped_frame_aligns_a_confirmed_target_without_estimated_range(self):
        tracker = FollowIntentController(FollowIntentSettings(early_alignment=True))
        observe(tracker, .1)
        observe(tracker, .2)
        clipped = tracker.update(.3, (290., 25., 320., 175.), IMAGE, -.65, gimbal_yaw_rad=-.1)
        self.assertIs(clipped.mode, FollowMode.TURN_ONLY)
        self.assertEqual(clipped.speed_m_s, 0.)
        self.assertLess(clipped.yaw_rate_rad_s, 0.)
        self.assertIsNone(clipped.area_scale)
        self.assertIs(tracker.update(.4, None).mode, FollowMode.STOP)

    def test_person_at_hold_scale_can_turn_before_the_axis_hits_its_yaw_limit(self):
        tracker = FollowIntentController(FollowIntentSettings(early_alignment=True))
        observe(tracker, .1, .53)
        observe(tracker, .2, .53)
        side = observe(tracker, .3, .53, u=266.)
        self.assertIs(side.mode, FollowMode.TURN_ONLY)
        self.assertLess(side.yaw_rate_rad_s, 0.)
        self.assertEqual(side.speed_m_s, 0.)

    def test_parked_base_anticipates_an_outward_target_while_it_is_well_inside_the_image(self):
        tracker = FollowIntentController(FollowIntentSettings(early_alignment=True))
        observe(tracker, .1, .53)
        observe(tracker, .2, .53)
        side = observe(tracker, .3, .53, u=180.)
        self.assertIs(side.mode, FollowMode.TURN_ONLY)
        self.assertEqual(side.reason, "VISIBLE_HOLD_ALIGNMENT")
        self.assertEqual(side.speed_m_s, 0.)
        self.assertGreater(abs(side.bearing_rad), .10)

    def test_parked_base_anticipates_target_crossing_its_centerline(self):
        tracker = FollowIntentController(FollowIntentSettings(early_alignment=True, confirmation_frames=3))
        for stamp, bearing in ((.0, -.12), (.1, -.12), (.2, -.13)):
            self.assertIs(tracker.update(stamp, box(.53), IMAGE, bearing).mode, FollowMode.STOP)
        for stamp, bearing in ((.333, -.034), (.40, -.008)):
            crossed = tracker.update(stamp, box(.53), IMAGE, bearing)
            self.assertEqual(crossed.reason, "VISIBLE_HOLD_ALIGNMENT")
            self.assertGreater(crossed.yaw_rate_rad_s, 0.)
            self.assertEqual(crossed.speed_m_s, 0.)

    def test_parked_base_ignores_small_bearing_jitter(self):
        tracker = FollowIntentController(FollowIntentSettings(early_alignment=True, confirmation_frames=3))
        for frame, bearing in enumerate((0., .01, -.01, .01, -.01, .01)):
            self.assertIs(tracker.update(.1*frame, box(.53), IMAGE, bearing).mode, FollowMode.STOP)

    def test_area_is_primary_and_height_remains_available_for_comparison(self):
        area = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3))
        height = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3, scale_metric="height"))
        for controller in (area, height):
            controller.update(.2, box(.40), IMAGE, 0.)
        narrower = box(.40, aspect=.10)
        area_result = area.update(.4, narrower, IMAGE, 0.)
        height_result = height.update(.4, narrower, IMAGE, 0.)
        self.assertGreater(area_result.speed_m_s, height_result.speed_m_s)
        self.assertAlmostEqual(area_result.height_fraction, .40)
        self.assertAlmostEqual(area_result.filtered_height_fraction, .40)
        self.assertAlmostEqual(area_result.area_scale, .40*math.sqrt(.10))
        self.assertGreater(area_result.filtered_area_scale, area_result.area_scale)
        self.assertLess(area_result.control_height_fraction, area_result.height_fraction)
        self.assertAlmostEqual(height_result.control_height_fraction, height_result.height_fraction)

    def test_area_rejects_horizontal_crop_before_using_a_smaller_box_as_motion(self):
        controller = FollowIntentController()
        observe(controller, .2)
        self.assertIs(observe(controller, .4).mode, FollowMode.FOLLOW)
        clipped = controller.update(.6, (0., 50., 30., 180.), IMAGE, .22)
        self.assertIs(clipped.mode, FollowMode.STOP)
        self.assertEqual(clipped.reason, "BOX_CLIPPED")

    def test_explicit_compensated_bearing_is_required_and_preserves_the_forward_sector(self):
        for invalid in (None, math.nan, math.pi/2):
            controller = FollowIntentController()
            intent = controller.update(.2, box(.30), IMAGE, invalid)
            self.assertEqual(intent.reason, "INVALID_BEARING")
            self.assertEqual(intent.speed_m_s, 0.)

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
        clipped = tracker.update(1.2, (142., 0., 178., 150.), IMAGE, 0.)
        self.assertIs(clipped.mode, FollowMode.STOP)
        self.assertEqual(clipped.reason, "BOX_CLIPPED")

    def test_turn_only_expresses_direction_but_does_not_ask_for_forward_motion(self):
        tracker = FollowIntentController(FollowIntentSettings(turn_only_rad=.42, bearing_hysteresis_rad=.05))
        observe(tracker, .2, u=300.)
        result = observe(tracker, .4, u=300.)
        self.assertIs(result.mode, FollowMode.TURN_ONLY)
        self.assertEqual(result.speed_m_s, 0.)
        self.assertAlmostEqual(result.yaw_rate_rad_s, -.35)

    def test_nearby_target_starts_body_alignment_before_gimbal_yaw_limit(self):
        tracker = FollowIntentController(FollowIntentSettings(filter_tau_s=.001))
        observe_side(tracker, .2, .26, .25)
        align = observe_side(tracker, .4, .26, .25)
        self.assertEqual(align.reason, "GIMBAL_YAW_MARGIN")
        self.assertIs(align.mode, FollowMode.TURN_ONLY)
        self.assertEqual(align.speed_m_s, 0.)
        self.assertGreater(align.yaw_rate_rad_s, 0.)
        self.assertIs(observe_side(tracker, .6, .18, .12).mode, FollowMode.TURN_ONLY)
        self.assertIs(observe_side(tracker, .8, .12, .08).mode, FollowMode.STOP)

    def test_normal_turn_and_lost_target_do_not_trigger_alignment(self):
        tracker = FollowIntentController(FollowIntentSettings(filter_tau_s=.001))
        observe_side(tracker, .2, -.26, -.12, height=.30)
        self.assertIs(observe_side(tracker, .4, -.26, -.12, height=.30).mode, FollowMode.FOLLOW)
        self.assertIs(observe_side(tracker, .6, -.27, -.25).mode, FollowMode.TURN_ONLY)
        lost = tracker.update(.8, None)
        self.assertIs(lost.mode, FollowMode.STOP)
        self.assertEqual((lost.speed_m_s, lost.yaw_rate_rad_s), (0., 0.))

    def test_close_off_axis_target_is_aligned_while_camera_still_has_margin(self):
        tracker = FollowIntentController()
        observe_side(tracker, .2, .30, .10, height=.55)
        target = observe_side(tracker, .4, .30, .10, height=.55)
        self.assertIs(target.mode, FollowMode.TURN_ONLY)
        self.assertEqual(target.speed_m_s, 0.)
        self.assertGreater(target.yaw_rate_rad_s, 0.)

    def test_target_moving_sideways_leads_with_arc_and_keeps_hard_limit_fallback(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=2., max_yaw_rate_rad_s=.53))
        observe_side(tracker, .2, 0., 0., height=.28)
        observe_side(tracker, .4, .04, .03, height=.28)
        moving = observe_side(tracker, .6, .19, .10, height=.28)
        self.assertIs(moving.mode, FollowMode.FOLLOW)
        self.assertGreater(moving.speed_m_s, .5)
        self.assertGreater(moving.yaw_rate_rad_s, .30)
        self.assertIs(observe_side(tracker, .8, .39, .27, height=.28).mode, FollowMode.FOLLOW)
        align = observe_side(tracker, 1., .56, .33, height=.28)
        self.assertIs(align.mode, FollowMode.TURN_ONLY)
        self.assertEqual(align.speed_m_s, 0.)

    def test_lateral_scale_increase_below_composition_scale_slows_the_arc(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=2.))
        observe_side(tracker, .2, .1, .06, height=.28)
        straight = observe_side(tracker, .4, .2, .14, height=.28)
        arc = observe_side(tracker, .6, .45, .251, height=.35)
        self.assertIs(arc.mode, FollowMode.FOLLOW)
        self.assertEqual(arc.reason, "LATERAL_APPROACH")
        self.assertGreater(arc.speed_m_s, 0.)
        self.assertLess(arc.speed_m_s, straight.speed_m_s)
        close = observe_side(tracker, .8, .51, .31, height=.48)
        self.assertEqual(close.speed_m_s, 0.)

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

    def test_retreating_box_starts_chasing_before_static_size_threshold(self):
        moving_target = FollowIntentController(FollowIntentSettings(
            target_height_fraction=.50, max_speed_m_s=1.45, scale_rate_gain_m=1.5))
        fixed_threshold = FollowIntentController(FollowIntentSettings(
            target_height_fraction=.50, max_speed_m_s=1.45))
        for controller in (moving_target, fixed_threshold):
            observe(controller, .0, .50)
            self.assertIs(observe(controller, .2, .497).mode, FollowMode.STOP)
        self.assertIs(observe(fixed_threshold, .4, .45).mode, FollowMode.STOP)
        self.assertGreater(observe(moving_target, .4, .45).speed_m_s, .2)
        self.assertEqual(moving_target.update(.6, None).speed_m_s, 0.)

    def test_scale_rate_brakes_when_the_box_grows(self):
        damped = FollowIntentController(FollowIntentSettings(
            target_height_fraction=.50, max_speed_m_s=1.45, scale_rate_gain_m=1.5, approach_stop_s=0.))
        baseline = FollowIntentController(FollowIntentSettings(
            target_height_fraction=.50, max_speed_m_s=1.45, approach_stop_s=0.))
        for controller in (damped, baseline):
            observe(controller, .0, .37)
            observe(controller, .2, .37)
        self.assertLess(observe(damped, .4, .41).speed_m_s, observe(baseline, .4, .41).speed_m_s)

    def test_fast_visual_approach_retracts_path_before_the_box_reaches_target(self):
        tracker = FollowIntentController(FollowIntentSettings(max_speed_m_s=1.3, filter_tau_s=.1))
        observe(tracker, 0., .33)
        self.assertIs(observe(tracker, .2, .33).mode, FollowMode.FOLLOW)
        self.assertEqual(observe(tracker, .4, .415).reason, "SCALE_APPROACH_STOP")
        self.assertEqual(observe(tracker, .6, .45).speed_m_s, 0.)
