"""Exercise the navigation callbacks with independently controlled ROS and steady clocks."""

from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry, OccupancyGrid
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

from rk_cameraman_nav2 import bringup, navigation_node as nav
from rk_cameraman_nav2.velocity_safety import InputTimeouts, Timed, State


def stamp(ns):
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


class SensorTimeTest(TestCase):
    start = 4_200_000_000

    def coordinator(self, locked):
        received = self.start/1e9 if locked else 10.
        n = SimpleNamespace(visual_lockstep=locked, clock=Clock(), clock_rewound=False,
                            depth_pairs=deque(), timeout=InputTimeouts(), tf_buffer=Mock(),
                            odom_stamp=0, obstacles_stamp=0, depth_stamp=0,
                            reference_stamp=self.start, reference=Timed(received),
                            raw=Timed(received), filtered=Timed(received), raw_velocity=(.5, 0.))
        n.record_depth_pair = lambda: nav.LocalNavigation.record_depth_pair(n)
        n.is_fresh_stamp = lambda s, d: nav.LocalNavigation.is_fresh_stamp(n, s, d)
        self.advance(n, 0)
        cloud = PointCloud2(width=1)
        cloud.header.frame_id = 'sensor'
        cloud.header.stamp = stamp(self.start)
        with patch.object(nav, 'monotonic', return_value=10.):
            nav.LocalNavigation.receive_depth(n, cloud)
            nav.LocalNavigation.receive_obstacles(n, cloud)
            grid = OccupancyGrid()
            grid.header.frame_id = 'odom'
            grid.header.stamp = stamp(self.start)
            grid.info.resolution = .1
            grid.info.width = grid.info.height = 1
            grid.data = [0]
            nav.LocalNavigation.receive_map(n, grid)
        self.odom(n, 10.)
        return n

    def advance(self, n, delta):
        nav.LocalNavigation.receive_clock(n, Clock(clock=stamp(self.start + delta)))

    def odom(self, n, now):
        odom = Odometry(child_frame_id='base_footprint')
        odom.header.frame_id = 'odom'
        odom.header.stamp = n.clock.clock
        with patch.object(nav, 'monotonic', return_value=now):
            nav.LocalNavigation.receive_odom(n, odom)
            nav.LocalNavigation.receive_odom_valid(n, Bool(data=True))

    def test_100_ms_ros_and_208_ms_steady(self):
        for lock, expected in [(False, State.DEPTH_STALE), (True, State.READY)]:
            with self.subTest(lock=lock):
                n = self.coordinator(lock)
                self.advance(n, 100_000_000)
                n.raw = n.filtered = Timed(nav.input_time(n, 10.208))
                self.assertEqual(nav.LocalNavigation.freshness(n, 10.208), expected)
                self.assertEqual(n.depth_wall_at, 10.)
                self.assertEqual(n.obstacles_wall_at, 10.)

    def test_paused_ros_clock_preserves_inputs_but_not_missing_tf(self):
        n = self.coordinator(True)
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.16), State.READY)
        self.assertEqual(nav.LocalNavigation.freshness(n, 11.), State.READY)
        n.tf_buffer.can_transform.return_value = False
        self.assertEqual(nav.LocalNavigation.freshness(n, 11.), State.TF_UNAVAILABLE)

    def test_standalone_commands_and_reference_expire_despite_paused_ros(self):
        n = self.coordinator(False)
        for now, expected in [(10.16, State.COMMAND_STALE), (11., State.REFERENCE_STALE)]:
            n.odom = n.odom_valid = n.depth = n.obstacles = Timed(now)
            self.assertEqual(nav.LocalNavigation.freshness(n, now), expected)

    def test_lockstep_commands_expire_on_ros_advance_even_if_sensors_fresh(self):
        n = self.coordinator(True)
        self.advance(n, 150_000_001)
        self.odom(n, 10.)
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.COMMAND_STALE)
        n.filtered = Timed(nav.input_time(n))
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.COMMAND_STALE)
        n.raw = Timed(nav.input_time(n))
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.READY)
        n.reference.valid = False
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.REFERENCE_INVALID)

    def test_lockstep_reference_expiry_and_unreceived_command(self):
        n = self.coordinator(True)
        n.filtered = Timed()
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.COMMAND_STALE)
        self.assertEqual(nav.LocalNavigation.freshness(n, 10., check_commands=False), State.READY)
        timeout = n.timeout
        for now, status in [(4.8, State.READY), (4.800000001, State.REFERENCE_STALE)]:
            current = Timed(now)
            self.assertEqual(timeout.check(200., current, current, n.reference, current, ros_now=now), status)

    def test_expiry_on_ros_advance_including_exact_boundary(self):
        n = self.coordinator(True)
        self.advance(n, 150_000_001)
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.ODOM_STALE)
        self.advance(n, 200_000_000)
        self.odom(n, 10.)
        n.raw = n.filtered = Timed(nav.input_time(n))
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.READY)
        self.advance(n, 200_000_001)
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.DEPTH_STALE)

    def test_missing_clock_and_delayed_source_fail_closed(self):
        n = self.coordinator(True)
        n.clock = Clock()
        self.assertFalse(n.is_fresh_stamp(1, .20))
        self.advance(n, 0)
        n.depth_stamp = self.start - 201_000_000
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.DEPTH_STALE)

    def test_invalid_data_and_rewind_fail_closed(self):
        n = self.coordinator(True)
        n.obstacles.valid = False
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.DEPTH_INVALID)
        n.obstacles.valid = True
        n.odom_valid.valid = False
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.ODOM_INVALID)
        self.advance(n, -1)
        self.assertTrue(n.clock_rewound)
        self.assertEqual(nav.LocalNavigation.freshness(n, 10.), State.ODOM_STALE)

    def test_map_timeout_and_unchanged_default(self):
        with patch.object(nav, 'braking_clearance', return_value=(3., 1., 2., False)):
            for lock, expected in [(False, State.DYNAMIC_MAP_UNAVAILABLE), (True, State.READY)]:
                n = self.coordinator(lock)
                n.velocity_limits, n.alignment = (2., 1.), None
                self.assertEqual(nav.LocalNavigation.dynamic_clearance(n, 11.)[-1], expected)
                self.advance(n, 600_000_001)
                self.assertEqual(nav.LocalNavigation.dynamic_clearance(n, 11.)[-1],
                                 State.DYNAMIC_MAP_UNAVAILABLE)

    def test_standalone_navigation_default_has_no_lockstep(self):
        with patch.object(bringup, 'Node', side_effect=lambda **kw: kw), \
                patch.object(bringup, 'write_parameters', return_value=('params.yaml', 1.7)):
            def args(**kwargs):
                return bringup.navigation_nodes(Path('.'), 1., 5., reference='external_limited',
                                                **kwargs)[0]['arguments']
            self.assertNotIn('--visual-lockstep', args())
            self.assertIn('--visual-lockstep', args(visual_lockstep=True))
