import math
import unittest

from rk_cameraman_follow.gimbal.visual_servo import GimbalServo


class GimbalServoTests(unittest.TestCase):
    def test_image_error_uses_optical_axis_sign_and_actual_joint_angles(self):
        servo = GimbalServo()
        result = servo.update(1., (240., 168.), (320, 240), (.14, .08))

        self.assertEqual(result.state, "TRACKING")
        self.assertAlmostEqual(result.error[0], .25)
        self.assertAlmostEqual(result.error[1], .20)
        self.assertGreater(result.target_rad[0], 0.)
        self.assertGreater(result.target_rad[1], 0.)
        self.assertLess(result.target_rad[0], .14)
        self.assertLess(result.target_rad[1], .08)

    def test_center_and_deadband_hold_the_measured_pose(self):
        servo = GimbalServo()
        result = servo.update(0., (161., 119.), (320, 240), (.14, -.07))
        self.assertEqual(result.target_rad, (.14, -.07))
        self.assertFalse(result.limited)

    def test_rate_lead_and_soft_angle_bounds(self):
        servo = GimbalServo()
        result = servo.update(0., (319., 239.), (320, 240), (0., 0.))
        first = result.target_rad
        for i in range(1, 301):
            previous = result.target_rad
            result = servo.update(i/15., (319., 239.), (320, 240), (0., 0.))
            self.assertGreaterEqual(result.target_rad[0] - previous[0], -.35/15. - 1e-12)
            self.assertGreaterEqual(result.target_rad[1] - previous[1], -.14/15. - 1e-12)
        self.assertLess(result.target_rad[0], first[0])
        self.assertGreaterEqual(result.target_rad[0], -.11)
        self.assertGreaterEqual(result.target_rad[1], -.07)
        self.assertFalse(result.limited)

        result = GimbalServo().update(301/15., (319., 239.), (320, 240), (-.33, -.11))
        self.assertEqual(result.target_rad, (-.34, -.115))
        self.assertTrue(result.limited)

    def test_loss_holds_first_measured_angles_and_reacquisition_reanchors(self):
        servo = GimbalServo()
        servo.update(1., (260., 160.), (320, 240), (.0, .0))
        missed = servo.update(1.1, None, (320, 240), (.05, -.02))
        self.assertEqual(missed.state, "LOST")
        self.assertEqual(missed.target_rad, (.05, -.02))
        self.assertIsNone(missed.error)
        self.assertEqual(servo.update(1.2, None, (320, 240), (.06, -.03)), missed)

        acquired = servo.update(1.3, (160., 120.), (320, 240), (.06, -.03))
        self.assertEqual(acquired.state, "TRACKING")
        self.assertEqual(acquired.target_rad, (.06, -.03))

    def test_search_waits_sweeps_toward_the_last_bearing_and_reverses_once(self):
        servo = GimbalServo(loss_strategy="search")
        pose = (.22, -.03)
        servo.update(0., (160., 120.), (320, 240), pose, target_bearing_rad=.40)
        results = []
        for i in range(1, 19):
            result = servo.update(i/5., None, (320, 240), pose)
            results.append(result)
            self.assertIsNone(result.error)
            self.assertEqual(result.target_rad[1], -.03)
            self.assertLessEqual(abs(result.target_rad[0]-pose[0]), .35/5.+1e-12)
            self.assertLessEqual(abs(result.target_rad[0]), .34)
            pose = result.target_rad
        self.assertEqual([result.state for result in results[:3]], ["LOST"]*3)
        self.assertGreater(results[3].target_rad[0], .22)
        angles = [result.target_rad[0] for result in results]
        peak = angles.index(max(angles))
        self.assertAlmostEqual(angles[peak], .34)
        self.assertEqual(angles[:peak+1], sorted(angles[:peak+1]))
        self.assertEqual(angles[peak:], sorted(angles[peak:], reverse=True))
        self.assertEqual(results[15].state, "SEARCH_EXHAUSTED")
        self.assertEqual(results[15:], [results[15]]*3)

    def test_search_right_uses_measured_yaw_lead_and_reanchors_on_reacquisition(self):
        servo = GimbalServo(loss_strategy="search")
        pose = (.03, .04)
        servo.update(0., (160., 120.), (320, 240), pose, target_bearing_rad=-.15)
        for i in range(1, 9):
            lost = servo.update(i/5., None, (320, 240), pose)
        self.assertEqual(lost.state, "SEARCHING")
        self.assertAlmostEqual(lost.target_rad[0], pose[0]-.11)
        acquired = servo.update(1.8, (160., 120.), (320, 240), pose, target_bearing_rad=-.10)
        self.assertEqual(acquired.state, "TRACKING")
        self.assertEqual(acquired.target_rad, pose)

    def test_search_without_a_valid_bearing_stays_at_first_measured_pose(self):
        servo = GimbalServo(loss_strategy="search")
        first = servo.update(0., None, (320, 240), (.08, .01))
        for i in range(1, 10):
            self.assertEqual(servo.update(i/5., None, (320, 240), (.10, .01)), first)

    def test_hold_ignores_the_search_bearing(self):
        servo = GimbalServo(loss_strategy="hold")
        servo.update(0., (160., 120.), (320, 240), (.08, .01), target_bearing_rad=.25)
        first = servo.update(.2, None, (320, 240), (.08, .01))
        for i in range(2, 20):
            self.assertEqual(servo.update(i/5., None, (320, 240), (.10, .01)), first)

    def test_search_stops_at_the_second_limit_without_another_sweep(self):
        servo = GimbalServo(loss_strategy="search", angle_limits_rad=(.09, .115))
        pose = (-.09, 0.)
        servo.update(0., (160., 120.), (320, 240), pose, target_bearing_rad=-.30)
        result = None
        for i in range(1, 13):
            result = servo.update(i/5., None, (320, 240), pose)
            pose = result.target_rad
        self.assertEqual(result.state, "SEARCH_EXHAUSTED")
        self.assertAlmostEqual(result.target_rad[0], +.09)

    def test_search_waits_for_stationary_base_without_extending_deadline(self):
        servo = GimbalServo(loss_strategy="search")
        pose = (.05, .02)
        servo.update(0., (160., 120.), (320, 240), pose, target_bearing_rad=.40)
        for i in range(1, 14):
            result = servo.update(i/5., None, (320, 240), pose, search_allowed=False)
            self.assertEqual(result.state, "LOST")
            self.assertEqual(result.target_rad, pose)
        result = servo.update(2.8, None, (320, 240), pose)
        self.assertEqual(result.state, "SEARCHING")
        self.assertAlmostEqual(result.target_rad[0], pose[0]+.07)
        result = servo.update(3.0, None, (320, 240), (.08, .02), search_allowed=False)
        self.assertEqual(result.state, "LOST")
        self.assertEqual(result.target_rad, (.08, .02))
        result = servo.update(3.2, None, (320, 240), (.08, .02), search_allowed=False)
        self.assertEqual(result.state, "SEARCH_EXHAUSTED")

    def test_missing_frames_and_clock_rewind_cancel_search(self):
        for resume_at in (1.2, 0.):
            with self.subTest(resume_at=resume_at):
                servo = GimbalServo(loss_strategy="search")
                servo.update(0., (160., 120.), (320, 240), (.05, .02), target_bearing_rad=.40)
                for i in range(1, 5):
                    result = servo.update(i/5., None, (320, 240), (.05, .02))
                self.assertEqual(result.state, "SEARCHING")
                result = servo.update(resume_at, None, (320, 240), (.07, .02))
                self.assertEqual(result.state, "LOST")
                self.assertEqual(result.target_rad, (.07, .02))
                for i in range(1, 10):
                    self.assertEqual(servo.update(resume_at+i/5., None, (320, 240), (.08, .02)), result)

    def test_rewound_clock_restarts_filter_and_target(self):
        servo = GimbalServo()
        servo.update(1., (50., 50.), (320, 240), (.12, .07))
        result = servo.update(0., (160., 120.), (320, 240), (0., 0.))
        self.assertEqual(result.target_rad, (0., 0.))
        self.assertEqual(result.error, (0., 0.))

    def test_invalid_feedback_is_rejected(self):
        servo = GimbalServo()
        with self.assertRaises(ValueError):
            servo.update(1., (160., 120.), (320, 240), (0., math.nan))
