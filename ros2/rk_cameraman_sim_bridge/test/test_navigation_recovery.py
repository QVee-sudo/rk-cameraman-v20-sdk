import unittest
from unittest.mock import Mock, patch

import rclpy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rk_cameraman_nav2.motion_command import navigation_command
from rk_cameraman_sim import MotionCommand
from rk_cameraman_sim_bridge.depth_projection import stamp
from rk_cameraman_sim_bridge.simulation_node import SimulationNode, NavigationSimulation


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
        with patch("rk_cameraman_sim_bridge.simulation_node.NavigationDepth") as depth:
            self.bridge = SimulationNode(self.sim, navigation_commands=True)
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

    def test_light_balance_holds_view_until_a_new_camera_command(self):
        self.bridge.gimbal_target = (-1., .08)
        for _ in range(self.sim.control_hz):
            self.bridge.step()
        hold = tuple(self.sim._sensor_state.joint(n).position_rad
                     for n in ("gimbal_yaw_joint", "gimbal_pitch_joint"))
        self.assertLess(hold[0], -.9)
        self.sim._recovery._begin_balance("balance")
        for _ in range(2*self.sim.control_hz):
            obs = self.bridge.step()
            self.assertEqual((obs.command.speed_m_s, obs.command.yaw_rate_rad_s), (0., 0.))
            self.assertEqual((obs.command.gimbal_yaw_rad, obs.command.gimbal_pitch_rad), hold)
            self.assertTrue(self.bridge.gimbal_stream_enabled(obs))
            if self.sim.recovery_phase == "drive":
                break
            self.assertFalse(obs.odometry_valid)
            self.assertEqual(self.bridge.publish_depth(obs), (0, 0))
        self.assertEqual(self.sim.recovery_phase, "drive")
        late = JointTrajectory(joint_names=["gimbal_yaw_joint", "gimbal_pitch_joint"],
                               points=[JointTrajectoryPoint(positions=[.25, .1])])
        late.header.stamp = stamp(obs.time_s)
        self.bridge.step()
        self.bridge.receive_gimbal(late)
        self.assertEqual(self.bridge.motion_command().gimbal_yaw_rad, hold[0])
        late.header.stamp = stamp(self.sim.time_s)
        self.bridge.receive_gimbal(late)
        self.assertEqual(self.bridge.motion_command().gimbal_yaw_rad, .25)

    def test_fall_discards_held_angles_until_reset_or_new_observation(self):
        recovery = self.sim._recovery
        recovery._begin_balance("balance")
        self.assertTrue(self.bridge.gimbal_stream_enabled(self.bridge.step()))
        recovery._check_balance(self.sim.observation, .7)
        self.assertFalse(self.bridge.gimbal_stream_enabled(self.sim.observation))
        self.assertIsNone(recovery.gimbal_hold)
        recovery._wait_to_rise("test")
        self.assertFalse(self.bridge.gimbal_stream_enabled(self.sim.observation))
        recovery._begin_balance("capture")
        self.assertIsNone(recovery.gimbal_hold)
        self.assertFalse(self.bridge.gimbal_stream_enabled(self.sim.observation))
        self.sim.reset()
        self.assertIsNone(recovery.gimbal_hold)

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
