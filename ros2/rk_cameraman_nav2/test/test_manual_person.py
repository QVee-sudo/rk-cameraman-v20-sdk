from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from geometry_msgs.msg import Twist
import mujoco

from rk_cameraman_nav2.manual_person import ManualPerson
from rk_cameraman_nav2.mujoco_bridge import make_world


class ManualPersonTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with TemporaryDirectory() as directory:
            path = make_world("follow_room", "follow-open", Path(directory))
            cls.model = mujoco.MjModel.from_xml_path(str(path))

    def setUp(self):
        self.data = mujoco.MjData(self.model)
        self.person = ManualPerson(self.model, self.data)
        self.person.update(0.)

    def position(self):
        mujoco.mj_forward(self.model, self.data)
        return self.person.pose

    @patch("rk_cameraman_nav2.manual_person.monotonic", return_value=10.)
    def test_diagonal_speed_limit_and_facing_while_stopped(self, clock):
        command = Twist()
        command.linear.x, command.linear.y = 2., 2.
        self.person.receive(command)
        self.person.update(.1)
        moving = self.position()
        self.assertAlmostEqual(moving.x_m, 2.85+2.**.5/10)
        self.assertAlmostEqual(moving.y_m, 2.**.5/10)
        self.person.receive(Twist())
        self.person.update(.2)
        self.assertEqual(self.position(), moving)

    @patch("rk_cameraman_nav2.manual_person.monotonic", return_value=10.)
    def test_command_timeout_and_reset_stop_person(self, clock):
        command = Twist()
        command.linear.x = .5
        self.person.receive(command)
        self.person.update(.1)
        clock.return_value += .31
        self.person.update(.2)
        self.assertAlmostEqual(self.position().x_m, 2.90)
        self.person.update(0.)
        self.person.update(.1)
        self.assertAlmostEqual(self.position().x_m, 2.85)

    @patch("rk_cameraman_nav2.manual_person.monotonic", return_value=10.)
    def test_invalid_command_clears_velocity(self, clock):
        command = Twist()
        command.linear.x = .5
        self.person.receive(command)
        command.linear.y = float("nan")
        self.person.receive(command)
        self.person.update(.1)
        self.assertAlmostEqual(self.position().x_m, 2.85)
