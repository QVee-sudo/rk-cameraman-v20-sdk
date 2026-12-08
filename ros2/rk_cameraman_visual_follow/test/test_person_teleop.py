import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped

from rk_cameraman_visual_follow.person_teleop import MAX_SPEED, PersonTeleop, keyboard_velocity


class PersonTeleopTest(unittest.TestCase):
    def test_release_one_direction_keeps_other_direction_held(self):
        keys = {"w", "d"}
        expected_axis = .5 / math.sqrt(2.)
        self.assertEqual(keyboard_velocity(keys, .5), (expected_axis, -expected_axis))
        keys.remove("d")
        self.assertEqual(keyboard_velocity(keys, .5), (.5, 0.))
        keys.remove("w")
        self.assertEqual(keyboard_velocity(keys, .5), (0., 0.))

    def test_direction_aliases_do_not_add_speed(self):
        self.assertEqual(keyboard_velocity({"w", "up", "s", "left"}, .6), (0., .6))

    def test_space_stops_even_with_direction_keys_held(self):
        self.assertEqual(keyboard_velocity({"w", "a", "space"}, .7), (0., 0.))

    def test_sprint_slider_preserves_combined_key_speed(self):
        self.assertAlmostEqual(math.hypot(*keyboard_velocity({"w", "a"}, MAX_SPEED)), 3.5)

    def test_person_speed_uses_simulation_timestamps_and_recovers_after_reset(self):
        panel = SimpleNamespace(person_position=None, person_speed_label=Mock())

        def pose(sec, nanosec, x, y):
            msg = PoseStamped()
            msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
            msg.pose.position.x, msg.pose.position.y = x, y
            PersonTeleop.show_person_pose(panel, msg)

        pose(4, 0, 1., 1.)
        pose(4, 100_000_000, 1.28, 1.21)
        self.assertIn("3.50", panel.person_speed_label.set.call_args.args[0])
        pose(1, 0, 0., 0.)
        self.assertIn("—", panel.person_speed_label.set.call_args.args[0])
        pose(1, 100_000_000, .32, 0.)
        self.assertIn("3.20", panel.person_speed_label.set.call_args.args[0])


if __name__ == "__main__":
    unittest.main()
