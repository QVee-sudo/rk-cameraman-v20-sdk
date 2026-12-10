import unittest
from unittest.mock import Mock, patch

import rclpy

from rk_cameraman_nav2.motion_command import navigation_command
from rk_cameraman_sim import MotionCommand
from rk_cameraman_sim_bridge.depth_projection import stamp
from rk_cameraman_sim_bridge.mujoco_bridge import MuJoCoBridge, NavigationSimulation


class NavigationRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.sim = NavigationSimulation("flat", "guided", recovery="experimental")
        self.addCleanup(self.sim.close)
        with patch("rk_cameraman_sim_bridge.mujoco_bridge.NavigationDepth") as depth:
            self.bridge = MuJoCoBridge(self.sim, navigation_commands=True)
        self.depth = depth.return_value
        self.addCleanup(self.bridge.destroy_node)
        self.bridge.clock_pub = Mock()
        self.bridge.valid_pub = Mock()
        self.bridge.odom_pub = Mock()
        self.bridge.recovery_pub = Mock()

    def test_fall_freezes_planar_odom_and_suppresses_navigation_inputs(self):
        body = self.sim._backend.data.body("base_link").id
        for _ in range(self.sim.control_hz*2):
            self.sim._backend.data.xfrc_applied[body, 4] = 24. if 1. <= self.sim.time_s < 1.5 else 0.
            previous = self.sim.observation
            obs = self.bridge.step()
            if self.sim.recovery_phase != "drive":
                break
        self.assertEqual(self.sim.recovery_phase, "balance")
        self.assertFalse(obs.odometry_valid)
        self.assertEqual((obs.odometry.x_m, obs.odometry.y_m), (previous.odometry.x_m, previous.odometry.y_m))
        self.assertFalse(self.bridge.valid_pub.publish.call_args.args[0].data)
        delayed = navigation_command(stamp(self.sim.time_s), 1, (.7, .1), "PLAN_ACCEPTED")
        self.bridge.receive_motion(delayed)
        self.assertFalse(self.bridge.navigation.current(self.sim.time_s, self.bridge.received_at_s).valid)
        self.assertEqual(self.bridge.publish_depth(obs), (0, 0))
        self.depth.render.assert_not_called()
        status = self.bridge.recovery_pub.publish.call_args.args[0].status[0]
        self.assertEqual(status.message, "balance")

    def test_neutral_releases_with_fresh_zero_and_discards_pre_recovery_motion(self):
        pending = navigation_command(stamp(self.sim.time_s), 1, (.7, .1), "PLAN_ACCEPTED")
        self.bridge.receive_motion(pending)
        self.sim._recovery.phase = "neutral"
        with patch.object(self.sim, "step", wraps=self.sim.step) as step:
            obs = self.bridge.step()
        command = step.call_args.args[0]
        self.assertIsInstance(command, MotionCommand)
        self.assertIsNotNone(command.stamp_s)
        self.assertEqual((command.speed_m_s, command.yaw_rate_rad_s), (0., 0.))
        self.assertEqual(self.sim.recovery_phase, "drive")
        self.assertTrue(obs.odometry_valid)
        self.assertFalse(self.bridge.navigation.current(self.sim.time_s, self.bridge.received_at_s).valid)

    def test_unsupported_pose_keeps_window_and_avoids_repeating_clock(self):
        self.bridge.step()
        self.sim._recovery.phase = "paused"
        self.sim._recovery.reason = "No validated action for this attitude"
        self.bridge.step()
        calls = self.bridge.clock_pub.publish.call_count
        self.bridge.step()
        self.assertEqual(self.bridge.clock_pub.publish.call_count, calls)
        self.assertFalse(self.bridge.valid_pub.publish.call_args.args[0].data)
        self.assertEqual(self.bridge.recovery_pub.publish.call_args.args[0].status[0].message, "paused")
