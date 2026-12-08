import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from rk_cameraman_nav2.avoidance_coordinator import AvoidanceCoordinator
from rk_cameraman_nav2.velocity_safety import InputTimeouts, Timed, VisualReferenceLease, visual_velocity_limits


class VisualSpeedTests(unittest.TestCase):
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
        goal, pending, velocity_pub = Mock(), Mock(), Mock()
        coordinator = SimpleNamespace(
            visual_reference=VisualReferenceLease(), reference_stamp=100, reference=Timed(),
            is_fresh_stamp=lambda *_: True, timeout=InputTimeouts(), path="old", guide_path="old",
            guided=True, geometry=(0, 1), submitted_geometry=(0, 1), goal=goal, pending=pending,
            goal_active=True, goal_reached=False, goal_aborted=False, goal_serial=7, clock_rewound=False,
            raw=Timed(1.), filtered=Timed(1.), raw_velocity=(.3, 0.), filtered_velocity=(.3, 0.),
            velocity_pub=velocity_pub,
        )
        coordinator.reconcile_goal = lambda fresh: AvoidanceCoordinator.reconcile_goal(coordinator, fresh)
        coordinator.clear_commands = lambda: AvoidanceCoordinator.clear_commands(coordinator)
        AvoidanceCoordinator.receive_visual_reference(coordinator, 102, speed_m_s=.3)
        AvoidanceCoordinator.receive_visual_reference(coordinator, 101)
        goal.cancel_goal_async.assert_called_once()
        self.assertFalse(coordinator.goal_active)
        self.assertFalse(coordinator.reference.valid)
        self.assertEqual(velocity_pub.publish.call_args.args[0].linear.x, 0.)
        self.assertEqual(coordinator.raw.received, -math.inf)

        AvoidanceCoordinator.receive_visual_reference(coordinator, 102, path=("new", (1, 2)))
        self.assertTrue(coordinator.reference.valid)
        coordinator.guide_path, coordinator.submitted_geometry = "new", (1, 2)
        delayed_goal = pending.result()
        delayed_goal.accepted = True
        AvoidanceCoordinator.accept_goal(coordinator, pending, 7)
        delayed_goal.cancel_goal_async.assert_called_once()
        self.assertFalse(coordinator.goal_active)


if __name__ == "__main__":
    unittest.main()
