"""Functional barrier with a fake executor and deterministic clocks, no ROS runtime."""

import os
from importlib.util import find_spec
from types import SimpleNamespace
from unittest import SkipTest, TestCase
from unittest.mock import Mock, patch

# The navigation-only build deliberately excludes the optional follow package.
if find_spec("rk_cameraman_follow") is None:
    raise SkipTest("Exposure handoff requires a full follow build")

from rk_cameraman_follow.vision_flow import FrameGate, receipt
from rk_cameraman_sim_bridge.visual_lockstep import (
    ExposureBarrier, WATCHDOG_NS, complete, horizon_ns,
)


SESSION = "12ab" * 8
ENABLED = {"RK_FOLLOW_LOCKSTEP": "1", "RK_FOLLOW_FLOW_MODE": "fix", "RK_FOLLOW_LOCKSTEP_SESSION": SESSION}


class LockstepTest(TestCase):
    def test_requires_explicit_session_and_positive_seconds(self):
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaises(ValueError):
                horizon_ns(SESSION, "26")
        with patch.dict(os.environ, ENABLED, clear=True):
            self.assertEqual(horizon_ns(SESSION, "26"), 26_000_000_000)
            self.assertEqual(horizon_ns(SESSION, "46"), 46_000_000_000)
            for invalid in ("0", "-1", "1.5", "", " 26", "NaN"):
                with self.assertRaises(ValueError):
                    horizon_ns(SESSION, invalid)
            with self.assertRaises(ValueError):
                horizon_ns("b" * 32, "26")

    def test_one_receipt_per_exposure(self):
        gate = FrameGate(SESSION)
        for stamp, outcome in enumerate(("done", "rate", "reject"), 1):
            gate.arm(stamp)
            poll = lambda _: gate.receive(receipt(SESSION, stamp, outcome))
            self.assertEqual(complete(gate, poll, lambda: False, lambda: 0), (outcome, 0))
            self.assertFalse(gate.pending)
            with self.assertRaises(ValueError):
                gate.arm(stamp)
        with self.assertRaises(RuntimeError):
            complete(gate, poll, lambda: False)

    def test_timeout_even_when_receipt_arrives_at_deadline(self):
        gate = FrameGate(SESSION)
        gate.arm(1)
        clock = iter((0, 0, WATCHDOG_NS))
        poll = lambda _: gate.receive(receipt(SESSION, 1, "done"))
        self.assertEqual(complete(gate, poll, lambda: False, clock.__next__), ("timeout", WATCHDOG_NS))
        self.assertTrue(gate.pending)
        with self.assertRaises(ValueError):
            gate.arm(2)

    def test_shutdown_and_replacement_do_not_release_physics(self):
        gate = FrameGate(SESSION)
        gate.arm(1)
        self.assertEqual(complete(gate, self.fail, lambda: True)[0], "shutdown")
        self.assertTrue(gate.pending)
        self.assertTrue(gate.receive(receipt(SESSION, 1, "replaced")))
        self.assertEqual(complete(gate, self.fail, lambda: False)[0], "invalid")
        self.assertTrue(gate.pending)

    def test_last_frame_requires_frozen_clock_and_matching_terminal_receipt(self):
        barrier = ExposureBarrier.__new__(ExposureBarrier)
        barrier.gate = FrameGate(SESSION)
        barrier.flow = Mock()
        barrier.now = lambda: 100
        barrier.stopping = lambda: False
        barrier.executor = Mock()
        barrier.executor.spin_once.side_effect = lambda **_: barrier.gate.receive(receipt(SESSION, 100, "done"))
        with self.assertRaises(RuntimeError):
            barrier.finish(100)
        with self.assertRaises(RuntimeError):
            barrier.wait(99)
        barrier.wait(100)
        with self.assertRaises(RuntimeError):
            barrier.finish(101)
        barrier.finish(100)
        barrier.flow.write.assert_called_with("settled", 100, 100, result="done")
        barrier.stopping = lambda: True
        with self.assertRaises(RuntimeError):
            barrier.finish(100)

    def test_physics_mutation_during_poll_fails(self):
        barrier = ExposureBarrier.__new__(ExposureBarrier)
        barrier.gate = FrameGate(SESSION)
        barrier.flow = Mock()
        barrier.now = Mock(side_effect=[10, 11])
        barrier.stopping = lambda: False
        barrier.executor = Mock()
        barrier.executor.spin_once.side_effect = lambda **_: barrier.gate.receive(receipt(SESSION, 10, "rate"))
        with self.assertRaisesRegex(RuntimeError, "failure"):
            barrier.wait(10)

    def test_discovery_requires_real_consumers_and_stable_graph(self):
        bridge = Mock()
        for name in ("clock_pub", "odom_pub", "valid_pub", "gimbal_image", "gimbal_info", "gimbal_joints"):
            setattr(bridge, name, SimpleNamespace(topic_name="/" + name, get_subscription_count=lambda: 1))
        barrier = ExposureBarrier.__new__(ExposureBarrier)
        barrier.receiver = Mock()
        barrier.stopping = lambda: False
        barrier.flow = Mock()
        nodes = [SimpleNamespace(node_name="monitor")]
        bridge.get_subscriptions_info_by_topic.return_value = nodes
        bridge.get_publishers_info_by_topic.return_value = nodes
        with patch("rk_cameraman_sim_bridge.visual_lockstep.sleep"), patch(
                "rk_cameraman_sim_bridge.visual_lockstep.monotonic_ns",
                side_effect=[0, 0, WATCHDOG_NS]):
            with self.assertRaisesRegex(RuntimeError, "handshake"):
                barrier.connect(bridge)
        nodes.extend(SimpleNamespace(node_name=name) for name in ("follow_bridge", "follow_planner"))
        with patch("rk_cameraman_sim_bridge.visual_lockstep.sleep"), patch(
                "rk_cameraman_sim_bridge.visual_lockstep.monotonic_ns",
                side_effect=[0, 0, 299_999_999, 300_000_000]):
            barrier.connect(bridge)
        barrier.flow.write.assert_called_with("connected", 0, 0, wait_ns=300_000_000, stable_ns=300_000_000)
