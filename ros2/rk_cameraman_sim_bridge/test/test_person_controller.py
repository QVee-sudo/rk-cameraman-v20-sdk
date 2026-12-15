import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Twist
import mujoco
import numpy as np

from rk_cameraman_sim_bridge.person_controller import ManualPerson
from rk_cameraman_sim_bridge.simulation_node import make_world
from rk_cameraman_sim_bridge.viewer.trajectory_overlay import draw_person_command


class ManualPersonTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with TemporaryDirectory() as directory:
            path = make_world("follow_room", "follow-open", Path(directory))
            tree = ET.parse(path)
            ET.SubElement(
                tree.find("worldbody"), "geom", name="yawed_test_screen", type="box", group="5",
                pos="5 0 1", size=".15 .70 1", quat=".7071067812 0 0 .7071067812",
            )
            ET.SubElement(tree.find("worldbody"), "geom", name="decorative_trail", type="box", group="5",
                          pos="0 0 0", size="20 20 .001", contype="0", conaffinity="0")
            ET.SubElement(tree.find("worldbody"), "geom", name="canopy", type="box", group="5",
                          pos="1 3 2.3", size=".5 .5 .6")
            ET.SubElement(tree.find("worldbody"), "geom", name="low_branch", type="box", group="5",
                          pos="3 3 2.2", size=".5 .5 .6")
            tree.write(path)
            cls.model = mujoco.MjModel.from_xml_path(str(path))

    def setUp(self):
        self.data = mujoco.MjData(self.model)
        self.person = ManualPerson(self.model, self.data)
        self.person.update(0.)

    def test_can_walk_under_canopy_but_not_through_low_branch(self):
        self.assertFalse(self.person._blocked((0., 3.), (2., 3.)))
        self.assertTrue(self.person._blocked((2., 3.), (4., 3.)))

    def command(self, x, y=0.):
        command = Twist()
        command.linear.x, command.linear.y = x, y
        self.person.receive(command)

    def advance(self, steps, dt=.01):
        for _ in range(steps):
            self.person.update(self.person.last_step_s + dt)

    def position(self):
        mujoco.mj_forward(self.model, self.data)
        return self.person.pose

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_custom_world_spawn_and_non_colliding_decorations(self, clock):
        self.person = ManualPerson(self.model, self.data, start_xy=(1., -.8))
        self.person.update(0.)
        self.assertEqual((self.position().x_m, self.position().y_m), (1., -.8))
        self.command(.6)
        self.advance(40)
        self.assertGreater(self.position().x_m, 1.1)
        self.person.update(0.)
        self.assertAlmostEqual(self.position().x_m, 1.)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_viewer_arrow_uses_combined_world_command_and_expires(self, clock):
        scene = mujoco.MjvScene(self.model, maxgeom=1)
        self.command(.5, -.5)
        draw_person_command(scene, self.person)
        self.assertEqual(scene.ngeom, 1)
        arrow = scene.geoms[0]
        self.assertEqual(arrow.type, mujoco.mjtGeom.mjGEOM_ARROW)
        np.testing.assert_allclose(arrow.mat[:, 2], (2**-.5, -2**-.5, 0.), atol=1e-6)

        self.command(0.)
        draw_person_command(scene, self.person)
        self.assertEqual(scene.ngeom, 0)

        self.command(0., .5)
        draw_person_command(scene, self.person)
        np.testing.assert_allclose(scene.geoms[0].mat[:, 2], (0., 1., 0.), atol=1e-6)
        clock.return_value += .31
        draw_person_command(scene, self.person)
        self.assertEqual(scene.ngeom, 0)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_diagonal_speed_ramps_to_limit_and_keeps_gait_phase_after_stopping(self, clock):
        self.command(math.sqrt(2.), math.sqrt(2.))
        self.advance(10)
        self.assertAlmostEqual(math.hypot(*self.person.velocity), .22)
        self.assertAlmostEqual(self.position().x_m - 2.85, self.position().y_m)
        self.advance(90)
        self.assertAlmostEqual(math.hypot(*self.person.velocity), 2.)

        before_stop = self.position()
        phase_before_stop = self.person.gait_s
        self.command(0.)
        self.advance(10)
        self.assertAlmostEqual(math.hypot(*self.person.velocity), 1.68)
        self.advance(60)
        stopped = self.position()
        actual_travel = math.hypot(stopped.x_m - before_stop.x_m, stopped.y_m - before_stop.y_m)
        self.assertAlmostEqual(self.person.gait_s - phase_before_stop, actual_travel / .95)
        self.assertAlmostEqual(stopped.yaw_rad, math.pi/4)
        phase_at_rest = self.person.gait_s
        self.advance(10)
        self.assertEqual(self.position(), stopped)
        self.assertEqual(self.person.gait_s, phase_at_rest)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_sprint_reaches_three_and_a_half_metres_per_second_then_stops(self, clock):
        # 朝开阔地的一侧跑，避开此测试模型中的屏风。
        self.command(-4.)
        self.advance(5)
        self.assertAlmostEqual(self.person.velocity[0], -.11)
        self.advance(155)
        self.assertAlmostEqual(self.person.velocity[0], -3.5)
        started = self.position()
        self.advance(20)
        self.assertAlmostEqual((self.position().x_m-started.x_m)/.2, -3.5)

        self.command(0.)
        self.advance(50)
        self.assertAlmostEqual(self.person.velocity[0], -1.9)
        self.advance(60)
        self.assertAlmostEqual(self.person.velocity[0], 0.)
        stopped = self.position()
        self.advance(20)
        self.assertEqual(self.position(), stopped)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_command_timeout_and_reset_stop_person(self, clock):
        self.command(.5)
        self.advance(25)
        before_timeout = self.position()
        self.assertAlmostEqual(self.person.velocity[0], .5)
        clock.return_value += .31
        self.advance(10)
        self.assertAlmostEqual(self.person.velocity[0], .18)
        self.advance(10)
        self.assertGreater(self.position().x_m, before_timeout.x_m)
        self.assertAlmostEqual(self.person.velocity[0], 0.)
        self.person.update(0.)
        self.advance(10)
        self.assertAlmostEqual(self.position().x_m, 2.85)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_invalid_command_clears_velocity(self, clock):
        self.command(.5)
        self.command(.5, float("nan"))
        self.advance(10)
        self.assertAlmostEqual(self.position().x_m, 2.85)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_abrupt_lateral_turn_limits_acceleration_and_facing_rate(self, clock):
        self.command(1.3)
        self.advance(60)
        old_velocity, old_yaw = self.person.velocity, self.position().yaw_rad
        self.command(0., 1.3)
        self.advance(1)
        dv = math.dist(old_velocity, self.person.velocity)
        dyaw = abs(self.position().yaw_rad - old_yaw)
        self.assertLessEqual(dv, .0220001)
        self.assertLessEqual(dyaw, .0250001)
        self.assertGreater(self.person.velocity[0], 0.)
        self.advance(51)
        self.assertGreaterEqual(self.position().yaw_rad, .6)
        self.assertLess(self.position().yaw_rad, math.pi/2)

    @patch("rk_cameraman_sim_bridge.person_controller.monotonic", return_value=10.)
    def test_yawed_screen_blocks_capsule_and_allows_motion_around_it(self, clock):
        self.command(1.3)
        self.advance(150)
        self.assertAlmostEqual(self.position().x_m, 4., delta=.025)
        self.assertAlmostEqual(self.position().y_m, 0.)
        gait_at_wall = self.person.gait_s
        self.advance(20)
        self.assertAlmostEqual(self.person.gait_s, gait_at_wall)

        self.command(0., 1.3)
        self.advance(100)
        self.assertGreater(self.position().y_m, .7)
        self.command(1.3)
        self.advance(180)
        self.assertGreater(self.position().x_m, 5.7)
