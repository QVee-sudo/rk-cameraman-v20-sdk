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
