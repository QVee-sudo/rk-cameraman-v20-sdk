import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from builtin_interfaces.msg import Time

from rk_cameraman_nav2.local_path_guide import Grid
from rk_cameraman_visual_follow.follow_intent import FollowIntent, FollowIntentController, FollowMode
from rk_cameraman_visual_follow.follow_planner import FollowPlanner
from rk_cameraman_visual_follow.follow_ros import ReferenceFrame, VisualReference, publish_reference


def make_reference(controller, speed):
    reference = VisualReference.__new__(VisualReference)
    reference.controller = controller
    reference.planner = FollowPlanner()
    reference.navigation_speed_m_s = speed
    reference.held_speed_cap = 0.
    grid = Grid(np.zeros((60, 100), dtype=np.int16), (-3., -3.), .2)
    reference.grid_at = Mock(return_value=grid)
    reference.path_pub, reference.limit_pub, reference.log, reference.stream = (Mock() for _ in range(4))
    return reference


class FollowWireTests(unittest.TestCase):
    def test_short_gap_holds_previous_wire_timestamp_and_consecutive_loss_stops(self):
        reference = make_reference(FollowIntentController(), 1.30)
        pose = ReferenceFrame((0., 0., 0.), (190., 190., 160., 120.), None)
        person = SimpleNamespace(track_id=1, confidence=.90, xyxy=(143., 82., 173., 120.))

        def frame(tick, target, status):
            image = SimpleNamespace(header=SimpleNamespace(stamp=Time(nanosec=tick*200_000_000)),
                                    width=320, height=240)
            reference.update(image, target, (0., 0.), pose, True,
                             bearing_rad=0. if target else None, target_status=status)
        frame(1, person, "TRACKING")
        frame(2, person, "TRACKING")
        stamp = reference.path_pub.publish.call_args.args[0].header.stamp
        count = reference.path_pub.publish.call_count
        self.assertTrue(reference.path_pub.publish.call_args.args[0].poses)
        frame(3, None, "COASTING")
        self.assertEqual(reference.path_pub.publish.call_count, count)
        self.assertEqual(reference.limit_pub.publish.call_args.args[0].header.stamp, stamp)
        frame(4, None, "LOST")
        self.assertEqual(reference.path_pub.publish.call_args.args[0].poses, [])

    def test_short_gap_revokes_if_map_is_unavailable(self):
        reference = make_reference(FollowIntentController(), 1.30)
        reference.held_speed_cap = 1.
        reference.grid_at.return_value = None
        pose = ReferenceFrame((0., 0., 0.), (190., 190., 160., 120.), None)
        image = SimpleNamespace(header=SimpleNamespace(stamp=Time(sec=3)), width=320, height=240)
        reference.update(image, None, (0., 0.), pose, True, target_status="COASTING")
        self.assertFalse(reference.path_pub.publish.call_args.args[0].poses)
        self.assertEqual(reference.held_speed_cap, 0.)

    def test_positive_reference_pairs_path_with_absolute_speed(self):
        path_pub, limit_pub = Mock(), Mock()
        stamp = Time(sec=3, nanosec=42)
        publish_reference(path_pub, limit_pub, stamp, ((1., 2., 0.), (2., 2.1, .2)), .42)
        path = path_pub.publish.call_args.args[0]
        limit = limit_pub.publish.call_args.args[0]
        self.assertEqual(path.header, limit.header)
        self.assertEqual(path.header.stamp, stamp)
        self.assertEqual(path.header.frame_id, "odom")
        self.assertEqual([pose.header for pose in path.poses], [path.header]*2)
        self.assertFalse(limit.percentage)
        self.assertAlmostEqual(limit.speed_limit, .42)

    def test_stop_revokes_the_path_without_sending_nav2_no_limit_sentinel(self):
        path_pub, limit_pub = Mock(), Mock()
        publish_reference(path_pub, limit_pub, Time(sec=3), (), 0.)
        self.assertEqual(path_pub.publish.call_args.args[0].poses, [])
        limit_pub.publish.assert_not_called()

    def test_small_forward_variations_do_not_change_the_wire_limit(self):
        reference = make_reference(Mock(), 1.45)
        image = SimpleNamespace(header=SimpleNamespace(stamp=Time(sec=3)), width=320, height=240)
        frame = ReferenceFrame((0., 0., 0.), (190., 190., 160., 120.), None)
        target = SimpleNamespace(track_id=1, xyxy=(125., 40., 180., 140.))
        for speed in (1.4499, 1.4497, .009):
            reference.controller.update.return_value = FollowIntent(FollowMode.FOLLOW, speed)
            reference.update(image, target, (0., 0.), frame, True)
        self.assertEqual([x.args[0].speed_limit for x in reference.limit_pub.publish.call_args_list], [1.44, 1.44])
        self.assertEqual(reference.path_pub.publish.call_args.args[0].poses, [])

    def test_preplanned_passage_caps_translation_without_raising_a_lower_limit(self):
        image = SimpleNamespace(header=SimpleNamespace(stamp=Time(sec=3)), width=320, height=240)
        frame = ReferenceFrame((0., 0., 0.), (190., 190., 160., 120.), None)
        target = SimpleNamespace(track_id=1, xyxy=(125., 40., 180., 140.))
        reference = make_reference(Mock(), 1.45)
        reference.planner.plan = Mock(return_value=("PASSAGE", ((0., 0., 0.), (1., 0., 0.))))
        for requested, expected in [(1.3, .80), (.35, .35)]:
            reference.controller.update.return_value = FollowIntent(FollowMode.FOLLOW, requested)
            reference.update(image, target, (0., 0.), frame, True)
            self.assertAlmostEqual(reference.limit_pub.publish.call_args.args[0].speed_limit, expected)

    def test_alignment_pairs_stationary_geometry_with_positive_system_limit(self):
        reference = make_reference(Mock(), .70)
        reference.controller.update.return_value = FollowIntent(FollowMode.TURN_ONLY, 0., .35, .30)
        time = Time(sec=3)
        image = SimpleNamespace(header=SimpleNamespace(stamp=time), width=320, height=240)
        target = SimpleNamespace(track_id=1, xyxy=(125., 40., 180., 140.))
        frame = ReferenceFrame((2., 3., .4), (190., 190., 160., 120.), None)
        reference.update(image, target, (.24, 0.), frame, True, bearing_rad=.31)
        path = reference.path_pub.publish.call_args.args[0]
        limit = reference.limit_pub.publish.call_args.args[0]
        self.assertEqual(len(path.poses), 2)
        self.assertEqual(path.poses[0].pose.position, path.poses[1].pose.position)
        self.assertEqual(path.header, limit.header)
        self.assertAlmostEqual(limit.speed_limit, .70)
        self.assertEqual(reference.controller.update.call_args.args[3], .31)
        self.assertEqual(reference.controller.update.call_args.kwargs["gimbal_yaw_rad"], .24)
        reference.limit_pub.reset_mock()
        reference.update(image, target, (.24, 0.), frame, False)
        self.assertEqual(reference.path_pub.publish.call_args.args[0].poses, [])
        reference.limit_pub.publish.assert_not_called()

    def test_search_and_unconfirmed_target_revoke_reference_and_recovery_reanchors(self):
        reference = make_reference(FollowIntentController(), 1.30)
        frame = ReferenceFrame((0., 0., 0.), (190., 190., 160., 120.), None, True)
        target = SimpleNamespace(track_id=1, xyxy=(145., 90., 170., 135.))

        def update(tick, observation, status):
            image = SimpleNamespace(header=SimpleNamespace(stamp=Time(nanosec=tick*100_000_000)),
                                    width=320, height=240)
            reference.update(image, observation, (0., 0.), frame, True,
                             bearing_rad=0. if observation else None, target_status=status)
            return reference.path_pub.publish.call_args.args[0].poses

        self.assertFalse(update(1, target, "TRACKING"))
        self.assertTrue(update(2, target, "TRACKING"))
        self.assertFalse(update(3, None, "LOST"))
        self.assertFalse(update(4, None, "CONFIRMING"))
        self.assertFalse(update(5, target, "TRACKING"))
        self.assertTrue(update(6, target, "TRACKING"))
        self.assertEqual(reference.limit_pub.publish.call_count, 2)

    def test_costmap_must_be_fresh_and_no_newer_than_image(self):
        reference = VisualReference.__new__(VisualReference)
        reference.maps = {700_000_000: (4.3, "stale"), 800_000_000: (4.8, "current"),
                          1_200_000_000: (4.9, "future")}
        with patch("rk_cameraman_visual_follow.follow_ros.monotonic", return_value=5.):
            self.assertEqual(reference.grid_at(Time(sec=1)), "current")
            self.assertIsNone(reference.grid_at(Time(nanosec=750_000_000)))
            self.assertIsNone(reference.grid_at(Time(sec=2)))

    def test_missing_map_revokes_a_tracked_targets_path(self):
        reference = make_reference(Mock(), .70)
        reference.controller.update.return_value = FollowIntent(FollowMode.FOLLOW, .4)
        image = SimpleNamespace(header=SimpleNamespace(stamp=Time(sec=3)), width=320, height=240)
        frame = ReferenceFrame((0., 0., 0.), (190., 190., 160., 120.), None)
        target = SimpleNamespace(track_id=1, xyxy=(125., 40., 180., 140.))
        reference.update(image, target, (0., 0.), frame, True)
        self.assertTrue(reference.path_pub.publish.call_args.args[0].poses)
        reference.grid_at.return_value = None
        image.header.stamp = Time(sec=4)
        reference.update(image, target, (0., 0.), frame, True)
        self.assertEqual(reference.path_pub.publish.call_args.args[0].poses, [])
        self.assertEqual(reference.limit_pub.publish.call_count, 1)
        self.assertEqual(reference.log.writerow.call_args.args[0][-1], "MAP_UNAVAILABLE")
