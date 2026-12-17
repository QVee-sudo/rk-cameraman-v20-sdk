import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

import mujoco

from rk_cameraman_sim_bridge.simulation_node import make_world, read_person_route


class FollowOpenTests(unittest.TestCase):
    def test_park_layouts_load_with_shared_assets_and_distinct_obstacles(self):
        obstacles = []
        for name in ("big_spring_park", "big_spring_park_dense"):
            with self.subTest(world=name), TemporaryDirectory() as directory:
                path = make_world(name, "follow-room", directory)
                model = mujoco.MjModel.from_xml_path(str(path))
                self.assertEqual(model.body("follow_person").name, "follow_person")
                for camera in ("follow_rgbd", "navigation_depth"):
                    self.assertEqual(model.camera(camera).name, camera)
                obstacles.append({
                    model.geom(i).name for i in range(model.ngeom)
                    if model.geom_bodyid[i] == 0 and model.geom_group[i] == 5
                    and model.geom_contype[i] and model.geom_conaffinity[i]
                })
        self.assertEqual(len(obstacles), 2)
        self.assertTrue(obstacles[0])
        self.assertLess(obstacles[0], obstacles[1])

    def test_open_fixture_reuses_body_and_enlarges_floor(self):
        with TemporaryDirectory() as directory:
            root = ET.parse(make_world("follow_room", "follow-open", directory)).getroot()
            world = root.find("worldbody")
            self.assertIsNotNone(world.find("./body[@name='base_link']"))
            self.assertIsNotNone(world.find("./body[@name='follow_person']"))
            self.assertEqual(world.find("./geom[@name='ground']").get("size"), "50 20 .05")
            self.assertFalse(any(geom.get("name", "").startswith("room_") for geom in world.findall("geom")))

    def test_sight_fixture_adds_shared_l2_obstacles_without_replacing_person_or_cameras(self):
        with TemporaryDirectory() as directory:
            sight = make_world("follow_room", "follow-sight", directory)
            model = mujoco.MjModel.from_xml_path(str(sight))
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)

        self.assertEqual(model.body("base_link").name, "base_link")
        self.assertEqual(model.body("follow_person").name, "follow_person")
        self.assertEqual(model.camera("follow_rgbd").name, "follow_rgbd")
        self.assertEqual(model.camera("navigation_depth").name, "navigation_depth")
        self.assertEqual(tuple(model.geom("ground").size), (50., 20., .05))
        for name, center, size in (
            ("map_SightScreen", (4.65, 1.55, 1.), (.75, .125, 1.)),
            ("map_Column", (.85, -2.25, 1.), (.3, .3, 1.)),
        ):
            with self.subTest(name=name):
                self.assertEqual(model.geom(name).group.item(), 5)
                self.assertEqual(model.geom(name).bodyid.item(), 0)
                self.assertEqual(tuple(model.geom(name).size), size)
                for actual, expected in zip(data.geom(name).xpos, center):
                    self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(abs(data.geom("map_SightScreen").xmat[3]), 1.)
        self.assertEqual(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "room_wall_left"), -1)

    def test_box_fixture_adds_box_to_open_follow_world(self):
        with TemporaryDirectory() as directory:
            world = ET.parse(make_world("follow_room", "follow-box", directory)).find("worldbody")
        box = world.find("./geom[@name='navigation_box']")
        self.assertEqual(box.get("pos"), "5.5 0 .30")
        self.assertEqual(box.get("group"), "5")
        self.assertIsNotNone(world.find("./body[@name='follow_person']"))
        self.assertIsNone(world.find("./geom[@name='room_wall_left']"))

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
