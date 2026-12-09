import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
from std_msgs.msg import Header

from rk_cameraman_nav2 import avoidance_coordinator as navigation
from rk_cameraman_nav2.avoidance_coordinator import AvoidanceCoordinator, alignment_yaw
from rk_cameraman_nav2.velocity_safety import InputTimeouts, State, Timed, VisualReferenceLease, visual_velocity_limits


def point(x=0., yaw=0.):
    return x, 0., 0., 0., 0., math.sin(yaw/2), math.cos(yaw/2)


def forward_path(*points):
    header = Header(frame_id="odom")
    poses = []
    for x in points:
        pose = PoseStamped(header=header)
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.
        poses.append(pose)
    return Path(header=header, poses=poses)


class VisualSpeedTests(unittest.TestCase):
    def test_external_route_resumes_near_robot_after_many_metres(self):
        route = forward_path(*(x/4 for x in range(49)))
        coordinator = SimpleNamespace(
            guided=True, visual_reference=None, guide_path=route, alignment=None,
            pose_xy=(7.26, .12), submitted_geometry=(), pending=None, canceling=set(),
            nav=Mock(), guide_status="REFERENCE_CLEAR", goal_serial=0, accept_goal=Mock(),
        )
        AvoidanceCoordinator.reconcile_goal(coordinator, True)
        submitted = coordinator.nav.send_goal_async.call_args.args[0].path
        self.assertGreaterEqual(submitted.poses[0].pose.position.x, 6.75)
        self.assertLessEqual(submitted.poses[0].pose.position.x, 7.26)
        self.assertEqual(submitted.poses[-1].pose.position.x, 12.)
        self.assertEqual(len(route.poses), 49)

    def test_recovery_heading_looks_forward_on_the_selected_guide(self):
        guide = np.array(((3.8, 0.), (4.2, 0.), (4.2, .8), (7.6, 0.)))
        self.assertGreater(navigation.guide_heading_error(guide, (4.1, 0.), 0.), 1.)
        self.assertAlmostEqual(navigation.guide_heading_error(guide, (4.1, 0.), math.pi/2), -.39,
                               delta=.04)
        self.assertIsNone(navigation.guide_heading_error(guide, (7.59, 0.), 0.))

    def test_recovery_requires_fresh_sensors_and_free_rotation(self):
        path = forward_path(0., 2.)
        coordinator = SimpleNamespace(
            recovery_reference=(), alignment=None, guide_path=path, odom_speed=0.,
            geometry=navigation.path_geometry(path), pose_xy=(0., 0.), pose_yaw=-1.,
            odom_twist=(0., 0., 0.), velocity_limits=(1., .35), map=object(),
            freshness=Mock(return_value=State.DEPTH_STALE), switch_alignment=Mock(),
        )
        with patch.object(navigation, "rotation_is_blocked", return_value=True) as blocked:
            self.assertFalse(AvoidanceCoordinator.update_recovery(coordinator, 1., .10))
            blocked.assert_not_called()
            coordinator.freshness.return_value = State.READY
            self.assertFalse(AvoidanceCoordinator.update_recovery(coordinator, 1., .10))
            coordinator.switch_alignment.assert_not_called()
            blocked.return_value = False
            self.assertTrue(AvoidanceCoordinator.update_recovery(coordinator, 1., .10))
        self.assertEqual(coordinator.recovery_reference, coordinator.geometry)
        coordinator.switch_alignment.assert_called_once_with(0.)

    def test_recovery_resumes_after_yaw_settles_even_if_action_is_active(self):
        geometry = (point(), point(2.))
        coordinator = SimpleNamespace(
            geometry=geometry, recovery_reference=geometry, goal_reached=False, alignment=.8,
            pose_yaw=.75, odom_speed=0., odom_twist=(0., 0., .18),
            freshness=Mock(return_value=State.READY), switch_alignment=Mock(),
        )
        self.assertFalse(AvoidanceCoordinator.update_recovery(coordinator, 1., 1.))
        coordinator.odom_twist = (0., 0., .01)
        self.assertTrue(AvoidanceCoordinator.update_recovery(coordinator, 1., 1.))
        self.assertEqual(coordinator.recovery_reference, ())
        coordinator.switch_alignment.assert_called_once_with(None)

    def test_controller_switch_waits_for_old_action_result(self):
        goal = SimpleNamespace(cancel_goal_async=Mock())
        coordinator = SimpleNamespace(
            goal=goal, goal_serial=3, guided=True, guide_path=forward_path(0., 2.),
            pending=None, canceling=set(), alignment=.8, nav=Mock(), guide_status="RECOVERY_ALIGNMENT",
            accept_goal=Mock(),
        )
        coordinator.cancel_goal = lambda handle: AvoidanceCoordinator.cancel_goal(coordinator, handle)
        AvoidanceCoordinator.reconcile_goal(coordinator, False)
        goal.cancel_goal_async.assert_called_once()
        AvoidanceCoordinator.reconcile_goal(coordinator, True)
        coordinator.nav.send_goal_async.assert_not_called()
        task = Mock()
        task.result.return_value.status = GoalStatus.STATUS_CANCELED
        AvoidanceCoordinator.finish_goal(coordinator, task, 3, goal)
        AvoidanceCoordinator.reconcile_goal(coordinator, True)
        self.assertEqual(coordinator.nav.send_goal_async.call_args.args[0].controller_id, "Align")

    def test_visual_guide_only_relays_upstream_path(self):
        path = forward_path(0., 2.)
        coordinator = SimpleNamespace(path=path, pose_xy=(0., 0.), map=object(),
                                      map_at=1., alignment=None, visual_reference=VisualReferenceLease(),
                                      publish_guide=Mock())
        with patch.object(navigation, "local_guide") as guide:
            AvoidanceCoordinator.update_guide(coordinator, 1.1)
        guide.assert_not_called()
        self.assertIs(coordinator.guide_path, path)
        coordinator.publish_guide.assert_called_once()
        AvoidanceCoordinator.update_guide(coordinator, 1.7)
        self.assertIsNone(coordinator.guide_path)
        self.assertEqual(coordinator.guide_status, "MAP_UNAVAILABLE")

    def test_high_speed_refresh_only_when_new_clear_path_restores_preview(self):
        for start, end, cap, elapsed, mode, pending, expected in (
            (1., 6.9, 2.99, .25, "REFERENCE_CLEAR", None, True),
            (.1, 6.8, 2.99, .25, "REFERENCE_CLEAR", None, False),
            (1., 5.95, 2.99, .25, "REFERENCE_CLEAR", None, False),
            (1., 6.9, 1.45, .25, "REFERENCE_CLEAR", None, False),
            (1., 6.9, 2.99, .10, "REFERENCE_CLEAR", None, False),
            (1., 6.9, 2.99, .25, "DETOUR", None, False),
            (1., 6.9, 2.99, .25, "REFERENCE_CLEAR", Mock(), False),
        ):
            with self.subTest(start=start, end=end, cap=cap, elapsed=elapsed, mode=mode, pending=pending):
                nav = Mock()
                coordinator = SimpleNamespace(
                    guided=True, visual_reference=VisualReferenceLease(), alignment=None, nav=nav,
                    submitted_geometry=(point(), point(5.9)), guide_path=forward_path(start, end),
                    submitted_at=1., guide_mode=mode, guide_status=mode, pending=pending, canceling=set(),
                    pose_xy=(start, 0.), dwb_horizon_s=1.7, goal_reached=False, goal_aborted=False,
                    goal_serial=7, accept_goal=Mock(),
                )
                with patch.object(navigation, "monotonic", return_value=1.+elapsed):
                    AvoidanceCoordinator.reconcile_goal(coordinator, True, speed_limit_m_s=cap)
                self.assertEqual(nav.send_goal_async.called, expected)

    def test_both_inputs_share_one_stamp_and_preserve_first_reception_time(self):
        lease = VisualReferenceLease()
        lease.receive(100, 1.0, speed_m_s=.3)
        self.assertFalse(lease.matched)
        lease.receive(100, 1.1, path=("path", "geometry"))
        self.assertTrue(lease.matched)
        self.assertEqual(lease.received, 1.0)
        self.assertEqual(lease.speed_m_s, .3)

    def test_pending_newer_lease_cannot_pair_with_old_limit(self):
        lease = VisualReferenceLease()
        lease.receive(100, 1.0, path=("path", "geometry"))
        lease.receive(101, 1.1, speed_m_s=.4)
        lease.receive(100, 1.2, speed_m_s=.3)
        self.assertFalse(lease.matched)
        self.assertEqual(lease.stamp, 101)

    def test_stop_cannot_be_rearmed_with_same_stamp(self):
        lease = VisualReferenceLease()
        lease.receive(100, 1.0, path=("path", "geometry"))
        lease.receive(100, 1.1)
        self.assertTrue(lease.revoked)
        lease.receive(100, 1.2, path=("path", "geometry"))
        lease.receive(100, 1.3, speed_m_s=.3)
        self.assertFalse(lease.matched)
        lease.receive(101, 1.4, path=("new_path", "geometry"))
        lease.receive(101, 1.5, speed_m_s=.3)
        self.assertTrue(lease.matched)

    def test_duplicate_not_allowed_to_refresh_or_raise_existing_limit(self):
        lease = VisualReferenceLease()
        lease.receive(100, 1.0, speed_m_s=.2)
        lease.receive(100, 1.1, speed_m_s=.5)
        lease.receive(100, 1.2, path=("path", "geometry"))
        self.assertEqual(lease.received, 1.0)
        self.assertEqual(lease.speed_m_s, .2)

    def test_speed_bounds_mirror_native_dwb_kinematics(self):
        self.assertEqual(visual_velocity_limits(1.5, (1., .35)), (1., .35))
        self.assertEqual(visual_velocity_limits(.4, (1., .35)), (.4, .35*.4))
        for speed in (0., -.05, math.nan, math.inf):
            self.assertIsNone(visual_velocity_limits(speed, (1., .35)))

    def test_empty_path_revokes_goal_even_after_a_newer_unmatched_limit(self):
        goal, pending, publish_motion = Mock(), Mock(), Mock()
        coordinator = SimpleNamespace(
            visual_reference=VisualReferenceLease(), reference_stamp=100, reference=Timed(),
            is_fresh_stamp=lambda *_: True, timeout=InputTimeouts(), path="old", guide_path="old",
            guided=True, geometry=(0, 1), submitted_geometry=(0, 1), goal=goal, pending=pending,
            goal_active=True, goal_reached=False, goal_aborted=False, goal_serial=7, clock_rewound=False,
            raw=Timed(1.), filtered=Timed(1.), raw_velocity=(.3, 0.), filtered_velocity=(.3, 0.),
            publish_motion=publish_motion, alignment=None, canceling=set(),
        )
        coordinator.reconcile_goal = lambda fresh: AvoidanceCoordinator.reconcile_goal(coordinator, fresh)
        coordinator.clear_commands = lambda: AvoidanceCoordinator.clear_commands(coordinator)
        coordinator.cancel_goal = lambda handle: AvoidanceCoordinator.cancel_goal(coordinator, handle)
        AvoidanceCoordinator.receive_visual_reference(coordinator, 102, speed_m_s=.3)
        AvoidanceCoordinator.receive_visual_reference(coordinator, 101)
        goal.cancel_goal_async.assert_called_once()
        self.assertFalse(coordinator.goal_active)
        self.assertFalse(coordinator.reference.valid)
        publish_motion.assert_called_once_with((0., 0.), State.REFERENCE_INVALID.value)
        self.assertEqual(coordinator.raw.received, -math.inf)

        AvoidanceCoordinator.receive_visual_reference(coordinator, 102, path=("new", (point(), point(1.))))
        self.assertTrue(coordinator.reference.valid)
        coordinator.guide_path, coordinator.submitted_geometry = "new", (1, 2)
        delayed_goal = pending.result()
        delayed_goal.accepted = True
        AvoidanceCoordinator.accept_goal(coordinator, pending, 7)
        delayed_goal.cancel_goal_async.assert_called_once()
        self.assertFalse(coordinator.goal_active)

    def test_alignment_is_two_same_xy_poses_with_bounded_nonzero_yaw_change(self):
        self.assertAlmostEqual(alignment_yaw((point(yaw=3.0), point(yaw=-2.9))), -2.9)
        for geometry in ((), (point(), point()), (point(), point(1., .3)),
                         (point(), point(yaw=.9)), (point(), point(yaw=.3), point(yaw=.4))):
            self.assertIsNone(alignment_yaw(geometry))

    def test_alignment_final_velocity_is_zero_translation_and_never_uses_stale_wrong_turn(self):
        state = SimpleNamespace(goal_active=True, pose_yaw=.2, alignment=.55,
                                filtered_velocity=(0., .30), raw_velocity=(0., .30))
        safety = AvoidanceCoordinator.safe_velocity
        self.assertEqual(safety(state, State.READY, (0., .35)), (0., .30))
        for raw_velocity in ((.2, .30), (0., -.30), (0., .40)):
            state.raw_velocity = raw_velocity
            self.assertEqual(safety(state, State.READY, (0., .35)), (0., 0.))
        state.raw_velocity = (0., .30)
        self.assertEqual(safety(state, State.DEPTH_STALE, (0., .35)), (0., 0.))
        state.pose_yaw = .54
        self.assertEqual(safety(state, State.READY, (0., .35)), (0., 0.))

    def test_alignment_switch_waits_for_matching_limit_then_clears_motion(self):
        coordinator = SimpleNamespace(
            visual_reference=VisualReferenceLease(), reference_stamp=100, reference=Timed(),
            is_fresh_stamp=lambda *_: True, timeout=InputTimeouts(), alignment=None, guide_path="moving",
            goal_serial=4, reconcile_goal=Mock(), clear_commands=Mock(), publish_motion=Mock(),
        )
        turn = (point(), point(yaw=.5))
        AvoidanceCoordinator.receive_visual_reference(coordinator, 101, path=("stationary", turn))
        self.assertIsNone(coordinator.alignment)
        coordinator.reconcile_goal.assert_not_called()
        AvoidanceCoordinator.receive_visual_reference(coordinator, 101, speed_m_s=1.30)
        self.assertAlmostEqual(coordinator.alignment, .5)
        self.assertEqual(coordinator.goal_serial, 5)
        coordinator.reconcile_goal.assert_called_once_with(False)
        coordinator.clear_commands.assert_called_once()
        coordinator.publish_motion.assert_called_once_with((0., 0.), "ALIGNMENT_SWITCH")


if __name__ == "__main__":
    unittest.main()
