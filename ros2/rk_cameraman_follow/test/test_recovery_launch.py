"""Exercise the launch and serial planner contracts without starting a ROS graph."""

from concurrent.futures import Future
from io import StringIO
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace as Data
from unittest import TestCase
from unittest.mock import Mock, patch


# Only the external dependencies are stand-ins. The argument parser,
# recovery adapter, expiry rules and node callbacks below are the SDK's code.
_EXTERNAL = """
    yaml numpy cv2 ament_index_python.packages launch launch.actions launch.event_handlers
    launch.launch_description_sources launch_ros.actions rk_cameraman_bringup.session
    rk_cameraman_nav2.bringup rk_cameraman_nav2.velocity_safety
    rclpy rclpy.clock rclpy.node rclpy.parameter rclpy.qos rclpy.signals rclpy.utilities
    builtin_interfaces.msg diagnostic_msgs.msg geometry_msgs.msg nav_msgs.msg rcl_interfaces.msg
    rk_cameraman_follow_interfaces.msg rk_cameraman_interfaces.msg rk_cameraman_interfaces.srv
    rosgraph_msgs.msg sensor_msgs.msg std_msgs.msg std_srvs.srv trajectory_msgs.msg
""".split()
with patch.dict(sys.modules, {name: Mock() for name in _EXTERNAL}):
    # Do not attach the stubbed modules to a package already used by other tests.
    for _name in tuple(sys.modules):
        if _name == "rk_cameraman_follow" or _name.startswith("rk_cameraman_follow."):
            del sys.modules[_name]
    sys.modules["rclpy.node"].Node = object
    from rk_cameraman_follow import warm_launch
    from rk_cameraman_follow.follow_node import BearingRecovery, FollowPlanner, session_recovery
    from rk_cameraman_follow.select_node import SelectOnce
    from rk_cameraman_follow.subject_node import SubjectFollowPlanner


SESSION = "5ab4" * 8
OUTPUT = Path("runs") / SESSION
ROBOT = dict(max_speed_m_s=3., max_yaw_rad_s=1.2, follow_distance_m=3.)


class LaunchTest(TestCase):
    def test_original_commands_override_inherited_settings(self):
        inherited = dict(RK_FOLLOW_RECOVERY="magnetic", RK_FOLLOW_SIM_MAGNETIC="1",
                         RK_FOLLOW_LOCKSTEP="1", RK_FOLLOW_FLOW_MODE="fix")
        for planner in ("2d", "subject"):
            args = warm_launch.options(["planner:=" + planner], ROBOT)
            self.assertEqual((args["person_route"], args["duration"], args["record"]), ("", "60", "false"))
            env = warm_launch.session_environment(args, OUTPUT, inherited)
            self.assertEqual(env["RK_FOLLOW_RECOVERY"], "off")
            self.assertEqual(env["RK_FOLLOW_SIM_MAGNETIC"], "0")
            self.assertEqual(env["RK_FOLLOW_LOCKSTEP"], "0")
            self.assertEqual(env["RK_FOLLOW_FLOW_MODE"], "off")
            with patch.dict(os.environ, env, clear=True):
                self.assertIsNone(session_recovery(Data(planner=planner), {}, SESSION))
                self.assertIsNone(session_recovery(Data(), {}, SESSION))  # cold planner

    def test_subject_modes_and_context_checks(self):
        for mode in ("visual", "magnetic"):
            args = warm_launch.options(["planner:=subject", "recovery:=" + mode], ROBOT)
            env = warm_launch.session_environment(args, OUTPUT, {})
            self.assertEqual(env["RK_FOLLOW_LOCKSTEP"], "0")
            with patch.dict(os.environ, env, clear=True):
                cfg = dict(recovery=mode)
                active = session_recovery(Data(planner="subject"), cfg, SESSION)
                self.assertEqual(active.topic, "/follow/phone_obs" if mode == "magnetic" else None)
                self.assertEqual(active.mode, "B")
                for unsupported in (Data(), Data(planner="2d")):
                    with self.assertRaises(ValueError):
                        session_recovery(unsupported, cfg, SESSION)
                with self.assertRaises(ValueError):
                    session_recovery(Data(planner="subject"), {}, SESSION)
                if mode == "magnetic":
                    del os.environ["RK_FOLLOW_SIM_MAGNETIC"]
                    with self.assertRaises(ValueError):
                        session_recovery(Data(planner="subject"), cfg, SESSION)

    def test_explicit_lockstep_separates_horizon_from_wall_time(self):
        argv = ["planner:=subject", "person_route:=route.json", "lockstep:=true", "record:=true"]
        args = warm_launch.options(argv, ROBOT)
        env = warm_launch.session_environment(args, OUTPUT, {})
        self.assertEqual((args["duration"], env["RK_FOLLOW_LOCKSTEP_SECONDS"]), ("160", "26"))
        self.assertEqual((env["RK_FOLLOW_LOCKSTEP"], env["RK_FOLLOW_FLOW_MODE"]), ("1", "fix"))
        self.assertEqual(env["RK_FOLLOW_LOCKSTEP_SESSION"], SESSION)
        self.assertEqual(env["RK_FOLLOW_TRACE_DIR"], str(OUTPUT / "flow"))
        args = warm_launch.options(argv + ["lockstep_seconds:=46", "duration:=240"], ROBOT)
        env = warm_launch.session_environment(args, OUTPUT, {"RK_FOLLOW_TRACE_DIR": "/tmp/aux"})
        self.assertEqual((args["duration"], env["RK_FOLLOW_LOCKSTEP_SECONDS"]), ("240", "46"))
        self.assertEqual(env["RK_FOLLOW_TRACE_DIR"], "/tmp/aux")

    def test_invalid_combinations(self):
        for arguments in (
            "planner:=2d recovery:=visual", "planner:=2d recovery:=magnetic",
            "planner:=subject recovery:=unknown", "planner:=subject recovery:=off recovery:=visual",
            "planner:=subject lockstep:=true", "planner:=subject lockstep:=yes",
            "planner:=subject lockstep_seconds:=0", "planner:=subject lockstep_seconds:=2.5",
            "planner:=subject duration:=nan", "planner:=subject record:=yes",
        ):
            with self.subTest(args=arguments), self.assertRaises(ValueError):
                warm_launch.options(arguments.split(), ROBOT)

    def test_missing_or_wrong_capability_never_starts_enabled_planner(self):
        channel, report = Mock(), Mock()
        good = dict(inferenceReady=True, trackingStateReset=True)
        report.read_text.return_value = json.dumps(good)
        channel.is_socket.return_value = False
        self.assertFalse(warm_launch.model_ready(channel, report))
        channel.is_socket.return_value = True
        self.assertTrue(warm_launch.model_ready(channel, report))
        with self.assertRaises(RuntimeError):
            warm_launch.model_ready(channel, report, "visual")
        report.read_text.return_value = json.dumps(dict(good, recoveryMode="visual"))
        self.assertTrue(warm_launch.model_ready(channel, report, "visual"))
        for mismatched in ("off", "magnetic"):
            with self.assertRaises(RuntimeError):
                warm_launch.model_ready(channel, report, mismatched)
        report.read_text.return_value = json.dumps(dict(good, recoveryMode="visual", trackingStateReset=False))
        with self.assertRaises(RuntimeError):
            warm_launch.model_ready(channel, report, "visual")


class PlannerReceiptTest(TestCase):
    def setUp(self):
        node = self.node = FollowPlanner.__new__(FollowPlanner)
        node.sim = 1_100_000_000
        node.cfg = dict(observation_sim_ms=300, observation_wall_ms=800, rgb_2d_hz=10)
        node.next_capture_sim = None
        node.reacquisition = BearingRecovery(SESSION)
        node.ctx = dict(session=SESSION)
        node.vision_log, node.status, node.pool = StringIO(), Mock(), Mock()
        node.rgb_update, node.flow_event = Mock(), Mock()
        node.controller, node.servo = Mock(), Mock()
        node.out, node.model_index = OUTPUT, 1
        node.previous_model_accepted = node.stopped = False
        node.pending = node.last_track = node.last = None
        node.capture_barrier, node.recovery_phase = -1, "drive"
        self.frame = Data(header=Data(stamp=Data(sec=1, nanosec=0)), capture_id=3)

    def finish(self, phase, *, wall_age=0, attempt=1, hint_expires=None):
        node = self.node
        row = dict(index=1, capture=self.frame, source_sim=1_000_000_000,
                   source_wall=2_000_000_000 - wall_age, image=None, imageSHA="hash",
                   bbox=[1., 2., 3., 4.] if phase == "recovered" else None,
                   recovery_request=dict(validUntilNs=hint_expires, bearingRad=.2),
                   result=dict(recovery=dict(phase=phase, attempt=attempt, hintUsed=hint_expires is not None)))
        node.future = Future()
        node.future.set_result(row)
        with patch("time.monotonic_ns", return_value=2_000_000_000):
            node.tick()
        return row

    def test_pending_receipt_is_one_shot_and_off_has_no_extra_fields(self):
        node = self.node
        row = self.finish("pending", hint_expires=node.sim + 1)
        self.assertTrue(node.previous_model_accepted)
        self.assertIsNone(row["bbox"])
        node.reacquisition.request = Mock(return_value={"mode": "B"})
        node.start(self.frame)
        self.assertEqual(node.pool.submit.call_args.kwargs, dict(recovery={"mode": "B"}, previous_accepted=True))
        self.assertFalse(node.previous_model_accepted)
        # 未到推理节拍的曝光只回执，不能消耗下一次推理或确认。
        self.frame.header.stamp.nanosec = 66_666_667
        node.start(self.frame)
        node.flow_event.assert_called_with("rate", self.frame)
        node.pool.submit.assert_called_once()
        node.reacquisition = None
        self.frame.header.stamp.nanosec = 133_333_333
        node.start(self.frame)
        self.assertEqual(node.pool.submit.call_count, 2)
        self.assertEqual(node.pool.submit.call_args.kwargs, {})

    def test_lockstep_waits_for_matching_clock_and_never_overwrites_the_waiter(self):
        node = self.node
        node.flow = Data(lockstep=True)
        node._await_clock, node.sim = None, 0
        node.capture = Mock()
        node.receive_capture(self.frame)
        node.capture.assert_not_called()
        with self.assertRaises(RuntimeError):
            node.receive_capture(self.frame)
        node.clock_message(Data(clock=self.frame.header.stamp))
        node.capture.assert_called_once_with(self.frame)
        self.assertIsNone(node._await_clock)

    def test_rejected_observation_cannot_seed_the_next_frame(self):
        node = self.node
        for phase in ("pending", "recovered"):
            row = self.finish(phase, hint_expires=node.sim)
            self.assertFalse(node.previous_model_accepted)
            self.assertIsNone(row["bbox"])
        self.finish("recovered", wall_age=800_000_001)
        self.assertFalse(node.previous_model_accepted)
        self.finish("recovered", attempt=0)
        self.assertFalse(node.previous_model_accepted)
        self.finish("recovered")
        self.assertTrue(node.previous_model_accepted)
        self.assertEqual(node.reacquisition.depth_barrier, 999_999_999)
        node.recovery_state(Data(status=[Data(name="recovery", message="brake")], header=self.frame.header))
        self.assertFalse(node.previous_model_accepted)
        self.assertEqual(node.capture_barrier, node.sim)
        node.rgb_update.reset_mock()
        self.finish("recovered")
        node.rgb_update.assert_not_called()
        self.assertFalse(node.previous_model_accepted)

    def test_selection_only_once_and_pre_selection_exposures_rejected(self):
        node = self.node
        node._record = Mock(return_value="")
        node._selected_steady_ns = None
        node.previous_model_accepted = True
        self.assertTrue(SelectOnce.select_once(node, None, Data()).success)
        self.assertFalse(node.previous_model_accepted)
        self.assertFalse(SelectOnce.select_once(node, None, Data()).success)
        self.frame.captured_steady_ns = node._selected_steady_ns
        SelectOnce.capture(node, self.frame)
        node.flow_event.assert_called_with("reject", self.frame, reason="before_selection")
        self.frame.captured_steady_ns += 1
        node.model_index = 0
        with patch("time.monotonic_ns", return_value=self.frame.captured_steady_ns + 800_000_001):
            SelectOnce.capture(node, self.frame)
        node.flow_event.assert_called_with("reject", self.frame, reason="first_frame_time")

    def test_stale_frozen_depth_and_invalid_box_are_discarded(self):
        node, frame = self.node, self.frame
        frame.rgb, frame.camera_info = Data(width=320, height=240), Data(k=())
        pose = Data(position=Data(x=0., y=0.), orientation=Data(w=1., z=0.))
        twist = Data(linear=Data(x=0., y=0.), angular=Data(z=0.))
        joints = Data(name=("gimbal_yaw_joint", "gimbal_pitch_joint"), position=(0., 0.))
        frame.state = Data(valid=True, joints=joints, odom_from_optical=(),
                           odometry=Data(pose=Data(pose=pose), twist=Data(twist=twist)))
        row = self.finish("recovered")
        row["bbox"] = [-10., 0., 4., 4.]
        node._active_pair = (frame, Data(stamp_ns=999_999_999), "available")
        node.get_parameter = Mock(return_value=Data(value=3.))
        node.controller.update.side_effect = StopIteration
        with self.assertRaises(StopIteration):
            SubjectFollowPlanner.rgb_update(node, row)
        self.assertIsNone(node.controller.update.call_args.kwargs["depth"])
        self.assertIsNone(node.controller.update.call_args.kwargs["target_id"])
        self.assertFalse(node.previous_model_accepted)
