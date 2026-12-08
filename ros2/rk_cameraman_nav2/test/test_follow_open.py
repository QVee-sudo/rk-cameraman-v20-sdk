import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

from rk_cameraman_nav2.mujoco_bridge import make_world, read_person_route


class FollowOpenTests(unittest.TestCase):
    def test_open_fixture_reuses_body_and_enlarges_floor(self):
        with TemporaryDirectory() as directory:
            root = ET.parse(make_world("follow_room", "follow-open", directory)).getroot()
            world = root.find("worldbody")
            self.assertIsNotNone(world.find("./body[@name='base_link']"))
            self.assertIsNotNone(world.find("./body[@name='follow_person']"))
            self.assertEqual(world.find("./geom[@name='ground']").get("size"), "50 20 .05")
            self.assertFalse(any(geom.get("name", "").startswith("room_") for geom in world.findall("geom")))

    def test_route_is_float_triplets_with_a_monotonic_clock_from_zero(self):
        with TemporaryDirectory() as directory:
            path = Path(directory)/"route.json"
            path.write_text(json.dumps([[0, 2.8, 0], [.5, 3., .05]]))
            self.assertEqual(read_person_route(path), ((0, 2.8, 0), (.5, 3., .05)))
            for route in ([[0, 2, 0]], [[.1, 2, 0], [1, 3, 1]], [[0, 2, 0], [0, 3, 0]],
                          [[0, 2, 0], [1, float("nan"), 0]], [[0, 2, 0], [1, 3, True]]):
                with self.subTest(route=route), self.assertRaises(ValueError):
                    path.write_text(json.dumps(route))
                    read_person_route(path)


if __name__ == "__main__":
    unittest.main()
