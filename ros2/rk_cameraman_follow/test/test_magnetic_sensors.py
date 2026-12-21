"""Deterministic body-frame fixtures. No recorded tracks or device SDKs."""

import math
import unittest

from rk_cameraman_follow.gimbal.magnetic_recovery import Compass, MagneticPDR


MS = 1_000_000
UP = (0, 0, 1)
NORTH = (0, 30, -35)
ZERO = (0, 0, 0)


def phone_field(heading):
    return (-30 * math.sin(heading), 30 * math.cos(heading), -35)


def pose(heading, pitch, roll, robot=False):
    """Construct body axes in east/north/up, then sample a fixed world field."""
    c, s = math.cos(heading), math.sin(heading)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    front = (s * cp, c * cp, sp)
    right = (c * cr + s * sp * sr, -s * cr + c * sp * sr, -cp * sr)
    out = (c * sr - s * sp * cr, -s * sr - c * sp * cr, cp * cr)
    axes = (front, tuple(-v for v in right), out) if robot else (right, front, out)
    up = [9.81 * u for _, _, u in axes]
    field = [30 * n - 35 * u for _, n, u in axes]
    return up, field


class TestCompass(unittest.TestCase):
    def test_phone_and_robot_axes_on_tilt(self):
        for robot in (False, True):
            for heading in (0, math.pi / 2, -math.pi / 2, -2.7, 2.7):
                compass = Compass((1, 0, 0) if robot else (0, 1, 0))
                up, field = pose(heading, 1.0, -0.71, robot)
                self.assertAlmostEqual(compass.update(0, up, field, ZERO), heading)
                self.assertEqual(compass.reason, "ok")
        self.assertEqual(Compass().update(0, UP, (0, -30, -35), ZERO), -math.pi)

    def test_roll_about_tilted_forward_does_not_change_heading(self):
        # Gyro dot up is nonzero during this rotation. Forward stays fixed.
        compass = Compass()
        for i in range(11):
            up, field = pose(1.2, 1.0, i * math.pi / 10)
            heading = compass.update(i * 100 * MS, up, field, (0, math.pi, 0))
            self.assertAlmostEqual(heading, 1.2)

    def test_wrap_and_complementary_correction(self):
        compass = Compass()
        start = math.radians(179)
        compass.update(0, UP, phone_field(start), ZERO)
        for i in (1, 2):
            heading = compass.update(i * 100 * MS, UP, phone_field(math.radians(-161)), ZERO)
            expected = start + math.radians(20) * (1 - math.exp(-0.2 * i))
            self.assertAlmostEqual(heading, expected - math.tau)

    def test_rejection_does_not_accept_sustained_magnetic_jump(self):
        compass = Compass()
        self.assertEqual(compass.update(0, UP, NORTH, ZERO), 0)
        for i in range(1, 16):
            self.assertIsNone(compass.update(i * 100 * MS, UP, (-30, 0, -35), ZERO))
            self.assertEqual(compass.reason, "innovation")
        self.assertEqual(compass.update(1600 * MS, UP, NORTH, ZERO), 0)
        at_gate = compass.update(1700 * MS, UP, phone_field(math.radians(35)), ZERO)
        self.assertGreater(at_gate, 0)

    def test_bad_sensors_and_geometry(self):
        examples = [
            (ZERO, NORTH, ZERO, "invalid_up"),
            ((1, 2), NORTH, ZERO, "invalid_up"),
            ((0, 1, 0.1), NORTH, ZERO, "vertical_forward"),
            (UP, None, ZERO, "invalid_field"),
            (UP, (0, math.nan, 0), ZERO, "invalid_field"),
            (UP, (0, 71, 0), ZERO, "invalid_field"),
            (UP, (0, 19, 0), ZERO, "invalid_field"),
            (UP, (0, 7.9, -50), ZERO, "weak_horizontal_field"),
            (UP, NORTH, (0, 0, math.inf), "invalid_gyro"),
            (UP, NORTH, (0, 21, 0), "invalid_gyro"),
        ]
        for up, field, rate, reason in examples:
            with self.subTest(reason=reason):
                compass = Compass()
                self.assertIsNone(compass.update(0, up, field, rate))
                self.assertEqual(compass.reason, reason)
        with self.assertRaises(ValueError):
            Compass(ZERO)
        compass = Compass()
        self.assertIsNone(compass.update(0, UP, NORTH, ZERO, calibrated=False))
        self.assertEqual(compass.reason, "uncalibrated")

    def test_source_clock(self):
        compass = Compass()
        for bad in (-1, 2**63, True, 0.1, None):
            self.assertIsNone(compass.update(bad, UP, NORTH, ZERO))
            self.assertEqual(compass.reason, "invalid_stamp")
        self.assertEqual(compass.update(0, UP, NORTH, ZERO), 0)
        self.assertEqual(compass.update(500 * MS, UP, NORTH, ZERO), 0)
        for stale in (500 * MS, 0):
            self.assertIsNone(compass.update(stale, UP, NORTH, ZERO))
            self.assertEqual(compass.reason, "non_monotonic")
        self.assertIsNone(compass.update(1000 * MS + 1, UP, NORTH, ZERO))
        self.assertEqual(compass.reason, "gap")


def tick(pdr, ms, az=0, *, calibrated=True):
    return pdr.update(ms * MS, UP, NORTH, ZERO, (0, 0, az), calibrated=calibrated)


class TestMagneticPDR(unittest.TestCase):
    def test_first_pair_keeps_original_headings_and_late_increment(self):
        pdr = MagneticPDR()
        rows = []
        for i in range(12):
            # A steady clockwise turn. Pulse 1 faces north, 2 east, 3 south.
            field = phone_field((i - 1) * math.pi / 10)
            vertical = {1: 2, 2: -2, 6: 2, 7: -2, 11: 2}.get(i, 0)
            rows.append(pdr.update(i * 100 * MS, UP, field, (0, 0, -math.pi),
                                   (0, 0, vertical)))
        self.assertTrue(all(row["valid"] for row in rows))
        self.assertEqual([r["steps"] for r in rows], [0] * 6 + [2] * 5 + [3])
        self.assertEqual([i for i, r in enumerate(rows) if r["lateStep"]], [6])
        late = rows[6]["lateStep"]
        self.assertEqual(late["stampNs"], 100 * MS)
        self.assertAlmostEqual(late["northM"], 0.68)
        self.assertAlmostEqual(late["eastM"], 0)
        self.assertAlmostEqual(rows[6]["eastM"], 0.68)
        self.assertAlmostEqual(rows[6]["northM"], 0.68)
        self.assertAlmostEqual(rows[11]["eastM"], 0.68)
        self.assertAlmostEqual(rows[11]["northM"], 0)

    def test_impulse_interval_bounds(self):
        for interval, count in ((300 * MS - 1, 0), (300 * MS, 2),
                                (950 * MS, 2), (950 * MS + 1, 0)):
            with self.subTest(interval=interval):
                pdr = MagneticPDR()
                tick(pdr, 0)
                tick(pdr, 100, 2)
                tick(pdr, 150, -3)
                if interval > 500 * MS:
                    tick(pdr, 500)
                    tick(pdr, 750)
                row = pdr.update(100 * MS + interval, UP, NORTH, ZERO, (0, 0, 2))
                self.assertEqual(row["steps"], count)

    def test_tilted_walk_horizontal_acceleration_and_restart_pair(self):
        up, field = pose(-math.pi / 2, 0.9, 0.4)
        pdr = MagneticPDR()
        for i in range(35):
            vertical = {1: 2, 2: -2, 6: 2, 7: -2, 28: 2, 29: -2, 33: 2}.get(i, 0)
            horizontal = (-up[1], up[0], 0)
            accel = [vertical * u / 9.81 + (-1)**i * x for u, x in zip(up, horizontal)]
            row = pdr.update(i * 100 * MS, up, field, ZERO, accel)
            self.assertEqual(row["steps"], 0 if i < 6 else (2 if i < 33 else 4))
            if i == 33:
                self.assertEqual(row["lateStep"]["stampNs"], 2800 * MS)
                self.assertAlmostEqual(row["lateStep"]["eastM"], -0.68)
        self.assertAlmostEqual(row["eastM"], -2.72)
        self.assertAlmostEqual(row["northM"], 0)

    def test_invalid_sample_then_gap_never_join_segments(self):
        pdr = MagneticPDR()
        tick(pdr, 0)
        tick(pdr, 100, 2)
        tick(pdr, 200, -2)
        self.assertEqual(tick(pdr, 600, 2)["steps"], 2)
        for i in (700, 800):
            bad = pdr.update(i * MS, UP, (-30, 0, -35), ZERO, ZERO)
            self.assertEqual(bad["reason"], "innovation")
            self.assertFalse(bad["valid"])
            self.assertIsNone(bad["headingRad"])
            self.assertIsNone(bad["lateStep"])
            self.assertEqual((bad["epoch"], bad["steps"], bad["northM"]), (0, 2, 1.36))
        start = tick(pdr, 900)
        self.assertEqual((start["epoch"], start["steps"], start["northM"]), (1, 0, 0))
        tick(pdr, 1000, 2)
        tick(pdr, 1100, -2)
        self.assertEqual(tick(pdr, 1601)["reason"], "gap")
        tick(pdr, 1650)
        isolated = tick(pdr, 1750, 2)
        self.assertEqual((isolated["epoch"], isolated["steps"]), (2, 0))
        self.assertEqual(tick(pdr, 1850, calibrated=False)["reason"], "uncalibrated")
        self.assertEqual(tick(pdr, 1950, math.nan)["reason"], "invalid_accel")
        self.assertEqual(tick(pdr, 2050)["epoch"], 3)


if __name__ == "__main__":
    unittest.main()
