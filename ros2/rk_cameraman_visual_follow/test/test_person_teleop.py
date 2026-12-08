import math
import unittest

from rk_cameraman_visual_follow.person_teleop import keyboard_velocity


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


if __name__ == "__main__":
    unittest.main()
