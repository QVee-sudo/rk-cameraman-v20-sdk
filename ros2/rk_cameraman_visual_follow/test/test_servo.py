import math
import unittest

from rk_cameraman_visual_follow.servo import GimbalServo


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
