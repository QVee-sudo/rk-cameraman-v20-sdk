import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_msgs.msg import Header

from rk_cameraman_nav2.avoidance_coordinator import AvoidanceCoordinator
from rk_cameraman_nav2.velocity_safety import InputTimeouts, Timed, VisualReferenceLease


def recovery_phase(phase, stamp):
    return DiagnosticArray(header=Header(stamp=Time(nanosec=stamp)), status=[
        DiagnosticStatus(name="v20_recovery", message=phase)])


class FallRearmTests(unittest.TestCase):
    def test_fall_revokes_previous_route_and_only_a_new_drive_phase_rearms(self):
        coordinator = SimpleNamespace(
            fall_phase="drive", fall_stamp=0, rearm_after=0, clear_costmap_future=None,
            map_cleared_at=0, goal_serial=2, reference=Timed(1.), path=object(), guide_path=object(),
            geometry=((1., 2.),), visual_reference=VisualReferenceLease(), depth_pairs=deque([1]),
            reconcile_goal=Mock(), clear_commands=Mock(), publish_guide=Mock(), guided=True,
        )
        AvoidanceCoordinator.receive_fall_state(coordinator, recovery_phase("balance", 100))
        self.assertEqual(coordinator.fall_phase, "balance")
        self.assertIsNone(coordinator.path)
        self.assertIsNone(coordinator.guide_path)
        self.assertFalse(coordinator.reference.valid)
        self.assertEqual(len(coordinator.depth_pairs), 0)
        coordinator.reconcile_goal.assert_called_once_with(False)
        coordinator.clear_commands.assert_called_once()

        AvoidanceCoordinator.receive_fall_state(coordinator, recovery_phase("drive", 90))
        self.assertEqual(coordinator.fall_phase, "balance")
        AvoidanceCoordinator.receive_fall_state(coordinator, recovery_phase("drive", 150))
        self.assertEqual(coordinator.fall_phase, "drive")
        self.assertEqual(coordinator.rearm_after, 150)

    def test_rearm_requires_cleared_map_and_two_new_depth_pairs_with_transforms(self):
        clear = Mock()
        clear.call_async.return_value.done.return_value = True
        clear.call_async.return_value.exception.return_value = None
        coordinator = SimpleNamespace(
            fall_phase="drive", rearm_after=100, clear_costmap_future=None, map_cleared_at=0,
            clear_costmap=clear, clock=SimpleNamespace(clock=Time(nanosec=110)), map=object(),
            map_stamp=100, odom_stamp=250, odom_valid=Timed(1.), depth_pairs=deque(),
            timeout=InputTimeouts(), tf_buffer=Mock(), is_fresh_stamp=Mock(return_value=True),
        )
        ready = AvoidanceCoordinator.ready_after_fall
        self.assertFalse(ready(coordinator, 1.))
        self.assertFalse(ready(coordinator, 1.))
        self.assertEqual(coordinator.map_cleared_at, 110)
        coordinator.map, coordinator.map_stamp = object(), 140
        coordinator.depth_pairs.extend(((105, "depth", "obstacles", 1.),
                                        (125, "depth", "obstacles", 1.)))
        self.assertFalse(ready(coordinator, 1.))
        coordinator.depth_pairs.append((130, "depth", "obstacles", 1.))
        coordinator.tf_buffer.can_transform.return_value = False
        self.assertFalse(ready(coordinator, 1.))
        coordinator.tf_buffer.can_transform.return_value = True
        self.assertTrue(ready(coordinator, 1.))
        self.assertEqual(coordinator.rearm_after, 0)
