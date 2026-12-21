"""Check the magnetic-to-odom transform independently of sensor simulation."""

import math
import unittest

from rk_cameraman_follow.gimbal.magnetic_recovery import MagneticPDR, MagneticRecovery


MS = 1_000_000
CAM = (0., 0., 1.)


def sample(ms, e=0., n=0., **fields):
    return dict(dict(stampNs=ms*MS, eastM=e, northM=n, epoch=0, valid=True), **fields)


def prepared():
    model = MagneticRecovery()
    model.anchor(0, 4, 0)
    model.robot(0, 0, math.pi/2)
    model.phone(sample(0, 7, 10), 0)
    return model


class EstimateTest(unittest.TestCase):
    def test_rotation_translation_and_independent_pan(self):
        # Rotate all world observations by theta. A physical east step must
        # still go to camera right when the lens points north.
        for degrees in (-180, -91, 0, 73, 179):
            theta = math.radians(degrees)
            c, s = math.cos(theta), math.sin(theta)
            model = MagneticRecovery()
            model.anchor(0, -5*s, 5*c)
            model.robot(0, theta, math.pi/2)
            model.robot(500*MS, theta + .3, math.pi/2 - .3)
            for ms in (0, 250, 500):
                model.phone(sample(ms, 12 + ms/500, -5), ms*MS)
            got = model.estimate(500*MS, (-s, c, .7), theta + math.pi/2)
            self.assertEqual(got["source"], "magnetic")
            self.assertAlmostEqual(got["x"], c-5*s)
            self.assertAlmostEqual(got["y"], s+5*c)
            self.assertAlmostEqual(got["bearingRad"], math.atan2(1., 4.))

    def test_no_anchor_no_geometry_no_hint(self):
        model = MagneticRecovery()
        model.robot(0, 0, 0.)
        model.phone(sample(0), 0)
        model.anchor(200*MS, 3., 0.)
        for time in (0, 200, 201):
            got = model.estimate(time*MS, (3., 0., .5), 0)
            self.assertEqual(got["source"], "none")
            self.assertIsNone(got["bearingRad"])

    def test_causal_against_preloaded_future(self):
        model = prepared()
        model.phone(sample(250, 7, 11), 300*MS)
        model.phone(sample(500, 7, 13), 510*MS)
        model.robot(500*MS, 0., math.pi/2)
        model.robot(530*MS, 0., None)
        model.anchor(600*MS, 20., 20.)
        before = model.estimate(500*MS, CAM, 0)
        self.assertEqual(before["packetNs"], 250*MS)
        self.assertEqual(before["anchorNs"], 0)
        self.assertAlmostEqual(before["y"], 1.)
        self.assertAlmostEqual(model.estimate(510*MS, CAM, 0)["y"], 3.)
        self.assertEqual(model.estimate(530*MS, CAM, 0)["source"], "visual")

    def test_north_agreement_after_wrap_and_boundary(self):
        for change in (0, 15, -15, 15.0001, -16):
            m = prepared()
            m.phone(sample(250), 250*MS)
            m.robot(250*MS, -math.pi, -math.pi/2 + math.radians(change))
            got = m.estimate(250*MS, CAM, 0.)
            self.assertEqual(got["source"], "magnetic" if abs(change) <= 15 else "visual")

    def test_discontinuity_requires_new_visual_fix(self):
        for bad in (sample(250, epoch=1), sample(250, valid=False), sample(251)):
            m = prepared()
            m.phone(bad, bad["stampNs"])
            m.phone(sample(500, epoch=1 if bad["epoch"] else 0), 500*MS)
            m.robot(500*MS, 0., math.pi/2)
            self.assertEqual(m.estimate(500*MS, CAM, 0)["source"], "visual")
            m.anchor(500*MS, 3., 1.)
            m.phone(sample(600, n=2., epoch=1), 600*MS)
            # A new break at 600 needs its own fresh visual anchor.
            m.anchor(600*MS, 3., 2.)
            m.phone(sample(700, n=2.68, epoch=1), 700*MS)
            got = m.estimate(700*MS, CAM, 0.)
            self.assertEqual(got["source"], "magnetic")
            self.assertAlmostEqual(got["y"], 2. + .68 * .2)

    def test_stale_alignment_falls_back_to_visual_only(self):
        model = prepared()
        for ms in range(250, 12001, 250):
            model.phone(sample(ms, 7, 12), ms*MS)
        model.robot(12000*MS, 0., math.pi/2)
        self.assertEqual(model.estimate(12000*MS, CAM, 0.)["source"], "magnetic")
        got = model.estimate(12000*MS+1, CAM, 0.)
        self.assertEqual((got["source"], got["reason"]), ("visual", "stale_alignment"))
        self.assertIsNone(got["packetNs"])

    def test_age_and_arrival_limits(self):
        m = prepared()
        m.phone(sample(250, 7, 11), 750*MS)
        m.robot(500*MS, 0., math.pi/2)
        m.robot(751*MS, 0., math.pi/2)
        self.assertEqual(m.estimate(750*MS, CAM, 0.)["source"], "magnetic")
        self.assertEqual(m.estimate(750*MS+1, CAM, 0.)["reason"], "no_current_robot_north")
        self.assertEqual(m.estimate(751*MS, CAM, 0.)["reason"], "no_fresh_phone")
        m.phone(sample(500), 1000*MS + 1)
        m.robot(1000*MS, 0., math.pi/2)
        self.assertEqual(m.estimate(1000*MS+1, CAM, 0.)["reason"], "invalid_phone_segment")

    def test_first_pair_straddling_last_rgb_position(self):
        # Two real pulse detections. Only the second one is after sight loss.
        for start, steps in ((0, 2), (100, 1), (300, 1), (600, 0)):
            pdr, m = MagneticPDR(), MagneticRecovery()
            for ms in range(0, 1201, 50):
                vertical = {100: 3., 150: -3., 600: 3., 650: -3.}.get(ms, 0.)
                p = pdr.update(ms*MS, (0, 0, 1), (0, 30, -35), (0, 0, 0), (0, 0, vertical))
                m.robot(ms*MS, 0, math.pi/2)
                m.phone(p, ms*MS)
            self.assertEqual(p["steps"], 2)
            m.anchor(start*MS, 5., 1.)
            got = m.estimate(1200*MS, CAM, 0.)
            self.assertAlmostEqual(got["y"], 1. + .68 * steps)
            self.assertAlmostEqual(got["x"], 5.)

    def test_visual_prior_decay_speed_and_blend(self):
        m = prepared()
        m.anchor(10*MS, 4., 0., 3., 4.)
        m.phone(sample(250, 7, 11), 250*MS)
        m.robot(260*MS, 0., math.pi/2)
        got = m.estimate(260*MS, CAM, 0)
        integral = 2. * (1. - math.exp(-.25/2.))
        self.assertAlmostEqual(got["blend"], .5)
        self.assertAlmostEqual(got["x"], 4. + .5 * 1.2 * integral)
        self.assertAlmostEqual(got["y"], .5 + .5 * 1.6 * integral)

    def test_bad_stream_rejected_without_advancing_time(self):
        m = prepared()
        for event in (lambda: m.phone(sample(0), 1), lambda: m.robot(1, True, 0.),
                      lambda: m.anchor(-1, 2, 3), lambda: m.phone(sample(10), 9*MS),
                      lambda: m.phone(sample(5, valid=1), 5*MS),
                      lambda: m.phone(sample(5, lateStep={}), 5*MS),
                      lambda: m.estimate(2, CAM, float("nan"))):
            with self.assertRaises(ValueError):
                event()
        m.robot(1, 0., 0.)
        m.phone(sample(1, epoch=2), MS)
        with self.assertRaises(ValueError):
            m.phone(sample(2, epoch=1), 2*MS)


if __name__ == "__main__":
    unittest.main()
