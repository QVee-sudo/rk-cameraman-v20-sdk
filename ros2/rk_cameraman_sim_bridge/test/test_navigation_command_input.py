import unittest

from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message, serialize_message

from rk_cameraman_nav2.motion_command import NAVIGATION_SOURCE, navigation_command
from rk_cameraman_sim_bridge.motion_command import NavigationCommandInput


class NavigationCommandTests(unittest.TestCase):
    def setUp(self):
        self.stamp = Time(sec=2)
        self.commands = NavigationCommandInput((3., .35), .15)

    def test_positive_yaw_with_zero_linear_speed_clears_without_braking(self):
        packet = navigation_command(self.stamp, 1, (0., .3), "PLAN_ACCEPTED")
        packet = deserialize_message(serialize_message(packet), type(packet))
        self.assertTrue(self.commands.receive(packet, 2., 10.))
        command = self.commands.current(2., 10.)
        self.assertEqual((command.speed_m_s, command.yaw_rate_rad_s), (0., .3))
        self.assertEqual(command.source, NAVIGATION_SOURCE)
        self.assertEqual(command.stamp_s, 2.)
        self.assertFalse(command.safety_stop.active)

    def test_planner_zero_and_goal_completion_are_ordinary(self):
        for reason in ("PLANNER_ZERO", "GOAL_REACHED"):
            packet = navigation_command(self.stamp, 1, (0., 0.), reason)
            self.assertFalse(packet.safety_stop)
            self.assertFalse(packet.rapid_stop)
            self.assertEqual(packet.reason, reason)

    def test_safety_reason_distinguishes_cap_sync_from_clearance_or_perception(self):
        for reason in ("REFERENCE_LIMIT_PENDING", "REFERENCE_LIMIT_EXCEEDED"):
            packet = navigation_command(self.stamp, 1, (0., 0.), reason)
            self.assertTrue(packet.safety_stop)
            self.assertFalse(packet.rapid_stop)
        for reason in ("DYNAMIC_CLEARANCE_STOP", "COLLISION_MONITOR_STOP", "DEPTH_STALE", "COMMAND_MISMATCH"):
            packet = navigation_command(self.stamp, 1, (0., 0.), reason)
            self.assertTrue(packet.safety_stop)
            self.assertTrue(packet.rapid_stop)
            self.assertEqual(packet.reason, reason)

    def test_same_clock_safety_edge_supersedes_an_earlier_motion_packet(self):
        move = navigation_command(self.stamp, 1, (1.2, 0.), "PLAN_ACCEPTED")
        stop = navigation_command(self.stamp, 2, (0., 0.), "DYNAMIC_CLEARANCE_STOP")
        self.assertTrue(self.commands.receive(move, 2., 10.))
        self.assertTrue(self.commands.receive(stop, 2., 10.))
        self.assertFalse(self.commands.receive(move, 2., 10.))
        command = self.commands.current(2., 10.)
        self.assertEqual(command.sequence, 2)
        self.assertTrue(command.safety_stop.active)
        self.assertTrue(command.safety_stop.rapid)

    def test_safety_clears_any_conflicting_velocity_before_publishing(self):
        packet = navigation_command(self.stamp, 1, (1.2, .2), "DYNAMIC_CLEARANCE_STOP")
        self.assertEqual((packet.speed_m_s, packet.yaw_rate_rad_s), (0., 0.))
        self.assertTrue(self.commands.receive(packet, 2., 10.))

    def test_missing_or_repeated_packets_cannot_refresh_command(self):
        packet = navigation_command(self.stamp, 1, (1.2, 0.), "PLAN_ACCEPTED")
        self.assertFalse(self.commands.current(2., 10.).valid)
        self.assertTrue(self.commands.receive(packet, 2., 10.))
        self.assertFalse(self.commands.receive(packet, 2.1, 10.1))
        self.assertFalse(self.commands.current(2.1, 10.16).valid)
        self.assertFalse(self.commands.current(2.16, 10.1).valid)
        self.assertFalse(self.commands.current(1.99, 10.1).valid)

    def test_lockstep_preserves_order_stop_and_ros_deadline(self):
        commands = NavigationCommandInput((3., .35), .15, visual_lockstep=True)
        move = navigation_command(self.stamp, 1, (1.2, 0.), "PLAN_ACCEPTED")
        self.assertTrue(commands.receive(move, 2., 10.))
        self.assertTrue(commands.current(2., 11.).valid)
        self.assertFalse(commands.receive(move, 2., 11.))
        self.assertTrue(commands.current(2.149999999, 11.).valid)
        self.assertFalse(commands.current(2.15, 11.).valid)
        stop = navigation_command(Time(sec=2, nanosec=150_000_000), 2, (0., 0.), "DEPTH_STALE")
        self.assertTrue(commands.receive(stop, 2.15, 11.))
        self.assertTrue(commands.current(2.15, 11.).safety_stop.active)
        commands.invalidate_through(2.15)
        self.assertFalse(commands.current(2.15, 11.).valid)

    def test_recovery_discards_buffer_and_delayed_packets_through_release_stamp(self):
        move = navigation_command(self.stamp, 1, (.7, .1), "PLAN_ACCEPTED")
        self.assertTrue(self.commands.receive(move, 2., 10.))
        self.commands.invalidate_through(2.05)
        self.assertFalse(self.commands.current(2.05, 10.05).valid)
        delayed = navigation_command(Time(sec=2, nanosec=50_000_000), 4, (.7, .1), "PLAN_ACCEPTED")
        self.assertFalse(self.commands.receive(delayed, 2.06, 10.06))
        new = navigation_command(Time(sec=2, nanosec=60_000_000), 5, (.7, .1), "PLAN_ACCEPTED")
        self.assertTrue(self.commands.receive(new, 2.06, 10.06))

    def test_foreign_future_or_malformed_packets_cannot_clear(self):
        stop = navigation_command(self.stamp, 1, (0., 0.), "DEPTH_STALE")
        self.assertTrue(self.commands.receive(stop, 2., 10.))
        future = navigation_command(Time(sec=3), 2, (1.2, 0.), "PLAN_ACCEPTED")
        self.assertFalse(self.commands.receive(future, 2., 10.01))
        foreign = navigation_command(self.stamp, 2, (1.2, 0.), "PLAN_ACCEPTED")
        foreign.source = "other"
        self.assertFalse(self.commands.receive(foreign, 2., 10.02))
        bad_stop = navigation_command(self.stamp, 2, (0., 0.), "DEPTH_STALE")
        bad_stop.speed_m_s = 1.2
        self.assertFalse(self.commands.receive(bad_stop, 2., 10.03))
        self.assertTrue(self.commands.current(2., 10.04).safety_stop.active)
