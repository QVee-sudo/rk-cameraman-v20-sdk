import unittest
from unittest.mock import Mock

from builtin_interfaces.msg import Time

from rk_cameraman_visual_follow.follow_ros import publish_reference


class FollowWireTests(unittest.TestCase):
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
