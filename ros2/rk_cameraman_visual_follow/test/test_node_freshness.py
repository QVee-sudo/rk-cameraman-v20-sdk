from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image

from rk_cameraman_visual_follow import gimbal_tracking_node as node
from rk_cameraman_visual_follow.servo import ServoResult


class TrackingTimeTests(unittest.TestCase):
    def setUp(self):
        image = Image(encoding="rgb8", width=2, height=2, step=6, data=bytes(12))
        image.header.stamp = Time(nanosec=200_000_000)
        self.node = SimpleNamespace(
            image_frames={200_000_000: (image, 0.)},
            joint_frames={200_000_000: (.1, .0)},
            clock_ns=200_000_000, last_frame_ns=0, period_ns=200_000_000,
            detector=Mock(), servo=Mock(), observe_only=False,
            command=Mock(), log=Mock(), stream=Mock(), annotation=None, reference=None,
        )
        self.node.detector.update.return_value = None
        self.node.servo.update.return_value = ServoResult("LOST", None, (.1, .0), False)

    def test_discards_stale_inference_without_advancing_the_servo(self):
        with patch.object(node, "monotonic", side_effect=(.10, .31, .31)):
            node.VisualGimbalTracker.tick(self.node)
        self.node.servo.update.assert_not_called()
        self.node.command.publish.assert_not_called()
        self.assertEqual(self.node.log.writerow.call_args.args[0][1], "STALE")

    def test_does_not_consume_future_image_pair_during_clock_reset(self):
        old_frame = self.node.image_frames[200_000_000][0]
        self.node.image_frames[9_000_000_000] = (old_frame, 0.)
        self.node.joint_frames[9_000_000_000] = (1.0, .0)
        with patch.object(node, "monotonic", side_effect=(.10, .11, .11)):
            node.VisualGimbalTracker.tick(self.node)
        self.assertEqual(self.node.last_frame_ns, 200_000_000)
        self.node.servo.update.assert_called_once_with(.2, None, (2, 2), (.1, .0))

    def test_f2_scan_requires_same_frame_stationary_odometry(self):
        self.node.reference = Mock(held_speed_cap=0.)
        self.node.status = Mock()
        self.node.detector.target.status = "CONFIRMING"
        for still in (False, True):
            self.node.last_frame_ns = 0
            self.node.reference.frame_at.return_value = SimpleNamespace(base_is_still=still)
            with patch.object(node, "monotonic", side_effect=(.10, .11)):
                node.VisualGimbalTracker.tick(self.node)
            self.assertEqual(self.node.servo.update.call_args.kwargs["search_allowed"], still)
            self.assertIsNone(self.node.reference.update.call_args.args[1])
            self.assertEqual(self.node.reference.update.call_args.kwargs["target_status"], "CONFIRMING")

    def test_f2_stale_inference_cannot_replace_confirmed_identity(self):
        self.node.reference = Mock(held_speed_cap=0.)
        self.node.reference.frame_at.return_value = SimpleNamespace(base_is_still=True)
        self.node.status = Mock()
        self.node.detector.target.track_id = 3

        def observe(_rgb, *, frame, allow_coast):
            self.node.detector.target.track_id = 4
            return SimpleNamespace(track_id=4)

        self.node.detector.update.side_effect = observe
        with patch.object(node, "monotonic", side_effect=(.10, .31)):
            node.VisualGimbalTracker.tick(self.node)
        self.assertEqual(self.node.detector.target.track_id, 3)
        self.node.detector.target.interrupt.assert_called_once()
        self.node.servo.update.assert_not_called()
        self.assertIsNone(self.node.reference.update.call_args.args[1])

    def test_f2_associates_with_same_frame_calibration_and_stops_without_it(self):
        self.node.reference = Mock(held_speed_cap=0.)
        self.node.status = Mock()
        self.node.detector.target.status = "LOST"
        camera = SimpleNamespace(base_is_still=False)
        self.node.reference.frame_at.return_value = camera
        with patch.object(node, "monotonic", side_effect=(.10, .11)):
            node.VisualGimbalTracker.tick(self.node)
        self.assertIs(self.node.detector.update.call_args.kwargs["frame"], camera)

        self.node.detector.update.reset_mock()
        self.node.last_frame_ns = 0
        self.node.reference.frame_at.return_value = None
        with patch.object(node, "monotonic", side_effect=(.10, .11)):
            node.VisualGimbalTracker.tick(self.node)
        self.node.detector.update.assert_not_called()
        self.node.detector.target.interrupt.assert_called_once()
        self.assertIsNone(self.node.reference.update.call_args.args[1])
