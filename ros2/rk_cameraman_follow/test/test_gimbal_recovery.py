"""Recovery adapter checks using public capture fields and no ROS or model runtime."""

import json
import math
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from rk_cameraman_follow.gimbal.bearing_recovery import BearingRecovery, BearingServo
from rk_cameraman_follow.gimbal.magnetic_adapter import STYLES
from rk_cameraman_follow.perception.recovery_policy import observation


NS = 1_000_000_000
TICK = NS // 10
BOX = [140., 80., 40., 80.]
SESSION = "test-session"


class Public(SimpleNamespace):
    def __getattr__(self, key):
        raise AssertionError("Unexpected capture input " + key)


def camera(t, *, yaw=0., rate=0., optical=0., y=0.):
    header = Public(stamp=Public(sec=t // NS, nanosec=t % NS))
    orientation = Public(w=math.cos(yaw / 2), z=math.sin(yaw / 2))
    odometry = Public(header=header, pose=Public(pose=Public(orientation=orientation)),
                      twist=Public(twist=Public(angular=Public(z=rate))))
    s, c = math.sin(optical), math.cos(optical)
    matrix = (s, 0., c, 0., -c, 0., s, y, 0., -1., 0., 1., 0., 0., 0., 1.)
    state = Public(header=header, joints=Public(header=header), odometry=odometry,
                   odom_from_optical=matrix)
    info = Public(header=header, k=(200., 0., 160., 0., 200., 120., 0., 0., 1.))
    return Public(header=header, state=state, rgb=Public(header=header, width=320, height=240),
                  camera_info=info)


def configured(strategy=None, **env):
    if strategy is not None:
        env["RK_FOLLOW_RECOVERY"] = strategy
    with patch.dict(os.environ, env, clear=True):
        return BearingRecovery.from_env(SESSION)


def packet(i, **changes):
    t = NS + i * TICK
    data = dict(session=SESSION, seq=i + 1, stampNs=t, arrivalNs=t, xM=0., yM=0.,
                lateStep=None, epoch=0, valid=True)
    data.update(changes)
    return json.dumps(data)


class RecoveryAdapterTests(unittest.TestCase):
    def frame(self, r, i, phase="tracking", *, capture=None, eligible=True, associated=True,
              delay=0, attempt=None, hint_used=False):
        t = NS + i * TICK
        request = r.request(capture or camera(t), i, t, t, -1)
        self.assertFalse(request["forceLost"])
        _, hint, status = observation(
            dict(frame=dict(width=320, capturedAtSimSeconds=t / NS), recovery=request), "B")
        self.assertIn(status, ("valid", "missing"))
        if attempt is None:
            attempt = r.attempt if phase == "tracking" else 1
        reply = dict(mode="B", phase=phase, attempt=attempt, hintUsed=hint_used)
        box = BOX if phase in ("tracking", "recovered") else None
        row = dict(index=i, source_sim=t, bbox=box, result=dict(recovery=reply),
                   recovery_request=request)
        meta = r.review(row, eligible, t + delay)
        if associated and box and not meta["reject"]:
            r.remember(t, .1)
            r.anchor_rgb(t, box)
        self.assertEqual(meta["p83"]["valid"], hint is not None)
        json.dumps(meta, allow_nan=False)
        return meta

    def episode(self, recovery, *, phone_bias=0., late=False, invalid=-1):
        # Through t=1.3 a stationary 1.70 m subject subtends 80 px at f=200 px.
        # At t=1.6 two strides appear together, optionally one before that anchor.
        dx, dy = math.sin(phone_bias), math.cos(phone_bias)
        for i in range(10):
            t = NS + i * TICK
            if recovery.topic:
                step = (dict(stampNs=NS + TICK, eastM=.68 * dx, northM=.68 * dy)
                        if late and i == 6 else None)
                d = 1.36 if i >= 6 else 0.
                self.assertTrue(recovery.receive(packet(i, xM=d * dx, yM=d * dy, lateStep=step,
                                                       valid=i != invalid), t, -1))
            meta = self.frame(recovery, i, "tracking" if i < 4 else "search")
            if i <= 4:
                self.assertIn(meta["request"]["source"], (None, "history"))
        return meta

    def test_default_off_and_explicit_profiles(self):
        self.assertIsNone(configured())
        self.assertIsNone(configured("off", RK_FOLLOW_MAGNETIC_STYLE="bad"))
        self.assertIsNone(configured(P79_MODE="B", P83_ARM="P", P83_STYLE="nom"))
        self.assertIsNone(configured("visual").topic)
        self.assertEqual(configured("magnetic").topic, "/follow/phone_obs")
        for style in STYLES:
            r = configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1", RK_FOLLOW_MAGNETIC_STYLE=style)
            self.assertEqual(r.style, style)
        with self.assertRaises(ValueError):
            configured("unknown")
        with self.assertRaises(ValueError):
            configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="true")
        with self.assertRaises(ValueError):
            configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1", RK_FOLLOW_MAGNETIC_STYLE="bad")

    def test_visual_coast_uses_only_associated_rgb_and_camera_pose(self):
        r = configured("visual", P79_FORCE_LOST_S="0.001")
        self.assertFalse(r.receive(packet(0), NS, -1))
        for i in range(4):
            self.frame(r, i, capture=camera(NS + i * TICK, y=.1 * i))
        self.assertAlmostEqual(r.last_anchor["vy"], 1.)
        self.frame(r, 4, "search")
        meta = self.frame(r, 5, "pending", capture=camera(NS + 5 * TICK, optical=.25))
        y = .3 + 2. * (1. - math.exp(-.2 / 2))
        self.assertAlmostEqual(meta["request"]["bearingRad"], .25 - math.atan2(y, 4.25))
        self.assertFalse(meta["p83"]["usedPhone"])
        self.assertIsNone(meta["p83"]["robot"])
        self.assertEqual(meta["reject"], "NO_CONFIRMED_BOX")

    def test_magnetic_requires_explicit_simulation_to_synthesize_north(self):
        for env in ({}, {"RK_FOLLOW_SIM_MAGNETIC": "0"}):
            meta = self.episode(configured("magnetic", **env))
            audit = meta["p83"]
            self.assertEqual(audit["robot"]["source"], "unavailable")
            self.assertIsNone(audit["robot"]["magneticUT"])
            self.assertIsNone(audit["robot"]["headingRad"])
            self.assertEqual(audit["estimate"]["robotIssue"], "robot_magnetometer_unavailable")
            self.assertEqual(audit["estimate"]["source"], "visual")
            self.assertFalse(audit["usedPhone"])
            self.assertAlmostEqual(meta["request"]["bearingRad"], 0.)

    def test_magnetic_displacement_sign_and_delayed_stride(self):
        for style in ("nom", "mp30", "rp30", "both30"):
            with self.subTest(style=style):
                r = configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1", RK_FOLLOW_MAGNETIC_STYLE=style)
                phone_bias = math.pi / 6 if style in ("mp30", "both30") else 0.
                meta = self.episode(r, phone_bias=phone_bias)
                angle = phone_bias - (math.pi / 6 if style in ("rp30", "both30") else 0.)
                audit = meta["p83"]
                self.assertTrue(audit["usedPhone"])
                self.assertEqual(audit["robot"]["source"], "ideal_odom")
                self.assertEqual(audit["estimate"]["source"], "magnetic")
                self.assertAlmostEqual(audit["x"], 4.25 + 1.36 * math.sin(angle))
                self.assertAlmostEqual(audit["y"], 1.36 * math.cos(angle))
                self.assertAlmostEqual(meta["request"]["bearingRad"], -math.atan2(audit["y"], audit["x"]))
        r = configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1")
        self.assertAlmostEqual(self.episode(r, late=True)["p83"]["estimate"]["deltaNorthM"], .68)

    def test_phone_schema_session_order_exposure_and_expiry(self):
        r = configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1")
        for text in (packet(0, depth=0.), packet(0, session="old"), packet(0, xM=math.nan),
                     packet(0, lateStep={}), packet(0, seq=True), packet(0)[:-1] + ',"seq":3}',
                     packet(0, arrivalNs=NS - 1), packet(0, arrivalNs=NS + 4 * TICK)):
            self.assertFalse(r.receive(text, NS, -1))
        self.assertTrue(r.receive(packet(0), NS + TICK, -1))
        self.assertFalse(r.receive(packet(0), NS + TICK, -1))
        self.assertEqual(self.frame(r, 0)["p83"]["phone"], [])
        self.assertTrue(self.frame(r, 1)["p83"]["phone"][0]["observed"])
        self.assertTrue(r.receive(packet(1), NS + TICK, -1))
        self.assertEqual(self.frame(r, 7)["p83"]["phone"][0]["reason"], "expired_packet")
        r.clear(2 * NS)
        self.assertFalse(r.receive(packet(10), 2 * NS, 2 * NS))
        self.assertFalse(r.packets or r.observed or r.last_anchor or r.history or r.estimator.latest)

    def test_invalid_segment_and_gyro_use_rgb_fallback(self):
        r = configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1")
        a = self.episode(r, invalid=5)["p83"]
        self.assertEqual(a["estimate"]["reason"], "invalid_phone_segment")
        self.assertFalse(a["usedPhone"])
        a = self.frame(r, 10, "search", capture=camera(2 * NS, rate=24.))["p83"]
        self.assertEqual(a["estimate"]["robotIssue"], "invalid_gyro")
        self.assertEqual(a["estimate"]["source"], "visual")

    def test_recovered_and_late_replies_cannot_seed_old_motion(self):
        for delay, reject in ((0, None), (3 * TICK, "EXPIRED_RECOVERY_HINT")):
            r = configured("visual")
            self.episode(r)
            meta = self.frame(r, 10, "recovered", delay=delay, hint_used=True)
            self.assertEqual(meta["reject"], reject)
            self.assertTrue(meta["reset"])
            self.assertEqual(r.depth_barrier, 2 * NS - (1 if reject is None else 0))
            self.assertFalse(r.last_anchor or r.rgb_track.samples)
            self.frame(r, 11, associated=False)
            self.assertEqual(self.frame(r, 12, eligible=False)["reject"], "INELIGIBLE_FRAME")
            self.assertEqual(self.frame(r, 13, attempt=0)["reject"], "OLD_ATTEMPT")
            self.assertFalse(r.rgb_track.samples)

    def test_mixed_capture_and_out_of_order_model_result(self):
        r = configured("magnetic", RK_FOLLOW_SIM_MAGNETIC="1")
        mixed = camera(NS)
        mixed.state.odometry.header = camera(NS + 1).header
        with self.assertRaises(ValueError):
            r.request(mixed, 0, NS, NS, -1)
        r.request(camera(NS), 0, NS, NS, -1)
        with self.assertRaises(ValueError):
            r.review(dict(index=1, source_sim=NS), True, NS)

    def test_search_waits_for_hold_and_standstill_then_stops_at_timeout(self):
        servo = BearingServo.tracking(loss_strategy="search")
        servo.update(0., (160., 120.), (320, 240), (0., 0.), target_bearing_rad=.1)
        servo.bearing_right = .5
        for i in range(1, 8):
            result = servo.update(i / 10, None, (320, 240), (0., 0.), search_allowed=i < 7)
            self.assertEqual(result.target_rad, (0., 0.))
        result = servo.update(.8, None, (320, 240), (0., 0.))
        self.assertEqual(result.state, "BEARING_SEARCH")
        self.assertAlmostEqual(result.target_rad[0], -.12)
        servo.timed_out = True
        result = servo.update(.9, None, (320, 240), (-.08, 0.))
        self.assertEqual(result.state, "SEARCH_EXHAUSTED")
        self.assertEqual(result.target_rad, (-.08, 0.))
