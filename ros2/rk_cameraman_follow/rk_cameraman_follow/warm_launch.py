"""Headless follow simulation. The subject planner can opt into visual or magnetic recovery."""

import json
import math
import os
from pathlib import Path
import sys
from time import monotonic_ns
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription, LaunchService
from launch.actions import (
    ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, TimerAction,
)
from launch.event_handlers import OnProcessStart, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from rk_cameraman_bringup.session import robot_config
from rk_cameraman_follow.configuration import config_id, load_profile
from rk_cameraman_follow.planning.follow_distance import simulation_target_scale
from rk_cameraman_nav2.bringup import navigation_limits, prediction_horizon
from rk_cameraman_nav2.velocity_safety import NAV_LINEAR_ACCEL_M_S2, command_limits


NS = 1_000_000_000
STARTUP_SECONDS = 220


def options(argv, robot):
    values = dict(
        planner="", recovery="off", person_route="", lockstep="false", lockstep_seconds="26",
        viewer="false", teleop="false", record="false", world="big_spring_park",
        duration="60", max_speed=str(robot["max_speed_m_s"]), max_yaw=str(robot["max_yaw_rad_s"]),
        follow_distance=str(robot["follow_distance_m"]), output_dir="~/.ros/rk_cameraman",
        model_config=os.getenv("RK_CAMERAMAN_MODEL_RUNTIME", "~/.config/rk_cameraman/model-runtime.json"),
    )
    seen = set()
    for argument in argv:
        key, sep, value = argument.partition(":=")
        if not sep or key not in values or key in seen or not value.strip():
            raise ValueError(f"Invalid or duplicate launch argument {argument!r}")
        seen.add(key)
        values[key] = value
    if values["planner"] not in ("2d", "subject"):
        raise ValueError("Specify planner:=2d or planner:=subject")
    if values["recovery"] not in ("off", "visual", "magnetic"):
        raise ValueError("recovery must be off, visual or magnetic")
    if values["planner"] != "subject" and values["recovery"] != "off":
        raise ValueError("Recovery requires planner:=subject")
    if any(values[key] != "false" for key in ("viewer", "teleop")):
        raise ValueError("This session requires viewer and teleop set to false")
    for key in ("record", "lockstep"):
        if values[key] not in ("true", "false"):
            raise ValueError(f"{key} must be true or false")
    seconds = values["lockstep_seconds"]
    if not seconds.isascii() or not seconds.isdecimal() or int(seconds) <= 0:
        raise ValueError("lockstep_seconds must be a positive integer")
    if values["lockstep"] == "true":
        if not values["person_route"]:
            raise ValueError("Lockstep simulation requires person_route")
        if "duration" not in seen:
            values["duration"] = "160"  # wall timeout, independent of the ROS horizon
    duration = float(values["duration"])
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError("duration must be positive and finite")
    return values


def session_environment(args, output, environ):
    """Explicit launch options take precedence over any inherited experiment settings."""
    lockstep = args["lockstep"] == "true"
    env = {
        "RK_FOLLOW_RECOVERY": args["recovery"],
        "RK_FOLLOW_SIM_MAGNETIC": "1" if args["recovery"] == "magnetic" else "0",
        "RK_FOLLOW_LOCKSTEP": "1" if lockstep else "0",
        "RK_FOLLOW_FLOW_MODE": "fix" if lockstep else "off",
    }
    if lockstep:
        env.update(
            RK_FOLLOW_LOCKSTEP_SESSION=output.name,
            RK_FOLLOW_LOCKSTEP_SECONDS=args["lockstep_seconds"],
            RK_FOLLOW_TRACE_DIR=environ.get("RK_FOLLOW_TRACE_DIR") or str(output / "flow"),
        )
    return env


def write_profile(output, robot, args, speed, yaw):
    config = get_package_share_path("rk_cameraman_follow") / "config"
    profile = yaml.safe_load((config / "tracking.yaml").read_text())
    profile.update(yaml.safe_load((config / "following.yaml").read_text()))
    profile.update(
        max_speed_m_s=float(speed), max_yaw_rad_s=float(yaw), manual_session=True,
        keep_frames=args["record"] == "true",
        target_height_fraction=simulation_target_scale(float(args["follow_distance"])),
        acceleration_m_s2=float(NAV_LINEAR_ACCEL_M_S2),
        prediction_horizon_s=float(prediction_horizon()),
        gimbal_limits_rad=[math.radians(v) for v in robot["gimbal_limits_deg"]],
        gimbal_rates_rad_s=robot["gimbal_rates_rad_s"], publish_turn_visibility=False,
    )
    if args["recovery"] != "off":
        profile["recovery"] = args["recovery"]
    settings = output / "profile.yaml"
    settings.write_text(yaml.safe_dump(profile, sort_keys=False))
    ctx = output / "context.json"
    ctx.write_text(json.dumps(dict(
        session=output.name, boot=uuid4().hex, epoch=1, config=config_id(load_profile(settings))
    )))
    return ["--config", str(settings), "--context", str(ctx)]


def model_ready(channel, report, recovery="off"):
    # The worker closes WARMUP.json before publishing its listening socket.
    if not channel.is_socket() or not report.is_file():
        return False
    data = json.loads(report.read_text(encoding="utf-8"))
    if (not isinstance(data, dict) or data.get("inferenceReady") is not True
            or data.get("trackingStateReset") is not True):
        raise RuntimeError(f"Warm-up did not qualify, see {report}")
    # Old warm workers had no recovery field and can only serve the original protocol.
    actual = data.get("recoveryMode", "off")
    if actual != recovery:
        raise RuntimeError(f"Requested recovery {recovery!r}, model reported {actual!r} in {report}")
    return True


class Startup:
    """Start the next readiness clock only when launch visits its dispatch action."""

    def __init__(self, output, planner, clock=monotonic_ns):
        self.path = output / "WARM_LAUNCH.jsonl"
        self.planner = planner
        self.clock = clock
        self.starts = {}
        self.exits = {}
        self.shutdown_reason = None

    def log(self, stage, event, **fields):
        now = self.clock()
        entry = dict(planner=self.planner, stage=stage, event=event, monotonic_ns=now,
                     elapsed_ns=now - self.starts.get(stage, now),
                     total_ns=now - self.starts.get("model", now), **fields)
        line = json.dumps(entry, ensure_ascii=False)
        with self.path.open("a", encoding="utf-8") as stream:
            print(line, file=stream)
        print("WARM_LAUNCH", line, flush=True)

    def on_exit(self, stage):
        def exited(event, context):
            self.exits[stage] = event.returncode
            self.log(stage, "exit", returncode=event.returncode, shutdown=context.is_shutdown)
            if not context.is_shutdown:
                raise RuntimeError(f"{event.process_name} exited unexpectedly ({event.returncode})")
            return []
        return exited

    def shutdown(self, event, context):
        self.shutdown_reason = event.reason
        self.log("session", "shutdown", reason=event.reason)
        return []

    def stage(self, name, process, seconds, ready, following):
        def started(event, context):
            self.log(name, "started", pid=event.pid)
            return []

        def dispatch(context):
            if context.is_shutdown:
                return []
            start = self.starts[name] = self.clock()
            deadline = min(start + seconds * NS, self.starts["model"] + STARTUP_SECONDS * NS)
            self.log(name, "dispatch", deadline_ns=deadline, timeout_s=seconds)

            def check(context):
                if context.is_shutdown:
                    return []
                try:
                    passed = self.clock() < deadline and ready()
                except Exception as error:
                    self.log(name, "invalid", reason=str(error))
                    raise
                remaining = deadline - self.clock()
                if remaining <= 0:
                    self.log(name, "timeout", deadline_ns=deadline)
                    raise TimeoutError(f"{name} startup deadline exceeded")
                if passed:
                    self.log(name, "ready")
                    return [following]
                return [TimerAction(period=min(0.1, remaining / NS),
                                    actions=[OpaqueFunction(function=check)])]

            return [process, OpaqueFunction(function=check)]

        return OpaqueFunction(function=lambda context: [
            RegisterEventHandler(OnProcessStart(target_action=process, on_start=started)),
            OpaqueFunction(function=dispatch),
        ])

    def simulation(self, action):
        def dispatch(context):
            if context.is_shutdown:
                return []
            now = self.clock()
            if now >= self.starts["model"] + STARTUP_SECONDS * NS:
                self.log("simulation", "timeout")
                raise TimeoutError("Session startup exceeded 220 seconds")
            self.starts["simulation"] = now
            self.log("simulation", "dispatch")
            return [action]
        return OpaqueFunction(function=dispatch)


def setup(context, *, args, robot, output, startup):
    runtime = Path(args["model_config"]).expanduser().resolve()
    if not runtime.is_file():
        raise FileNotFoundError(runtime)
    speed, _ = navigation_limits(args["max_speed"], None, reference="external_limited")
    speed, yaw = command_limits("guided", speed, yaw_limit=float(args["max_yaw"]))
    shared = write_profile(output, robot, args, speed, yaw)
    channel = Path("/tmp") / f"rk-follow-{output.name}.sock"
    socket_env = {"CAMERAMAN_MODEL_SOCKET": str(channel)}
    model_dir = output / "model"
    ready_file = output / "follow.ready"
    model = ExecuteProcess(
        cmd=[sys.executable, "-B", "-m", "rk_cameraman_follow.perception.warm_server",
             "--runtime", str(runtime), "--out", str(model_dir), "--image-root", str(output.parent)],
        name="warm_server", additional_env=socket_env, output="screen", on_exit=startup.on_exit("model"),
    )
    planner = ExecuteProcess(
        cmd=[sys.executable, "-B", "-m", "rk_cameraman_follow.select_node",
             "--planner", args["planner"], *shared, "--out", str(output)],
        name="select_node", additional_env=socket_env, output="screen", on_exit=startup.on_exit("planner"),
    )
    bridge = Node(
        package="rk_cameraman_follow", executable="follow_bridge", output="screen",
        arguments=[*shared, "--log", str(output / "adapter.csv"), "--ready-file", str(ready_file)],
        on_exit=startup.on_exit("bridge"),
    )
    start = get_package_share_path("rk_cameraman_bringup") / "launch/simulation.launch.py"
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(start)),
        launch_arguments=dict(
            scene="follow-room", world=args["world"], reference="external_limited",
            manual_person="false" if args["person_route"] else "true",
            person_route=args["person_route"], viewer=args["viewer"], max_speed=str(speed), max_yaw=str(yaw),
            output_dir=str(output / "navigation"), duration=args["duration"],
        ).items(),
    )
    bridge_stage = startup.stage("bridge", bridge, 20, ready_file.is_file, startup.simulation(simulation))
    planner_stage = startup.stage("planner", planner, 20, (output / "select.ready").is_file, bridge_stage)
    model_stage = startup.stage(
        "model", model, 180,
        lambda: model_ready(channel, model_dir / "WARMUP.json", args["recovery"]), planner_stage
    )
    env = {
        **session_environment(args, output, context.environment),
        "ROS_DOMAIN_ID": context.environment.get("ROS_DOMAIN_ID", "79"),
        "ROS_LOCALHOST_ONLY": context.environment.get("ROS_LOCALHOST_ONLY", "1"),
        "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "LP_NUM_THREADS": "2",
    }
    return [
        *(SetEnvironmentVariable(k, v) for k, v in env.items()),
        LogInfo(msg=f"跟拍会话 {output}，等待上层就绪"),
        RegisterEventHandler(OnShutdown(on_shutdown=startup.shutdown)),
        model_stage,
    ]


def main():
    robot = yaml.safe_load(robot_config().read_text(encoding="utf-8"))
    args = options(sys.argv[1:], robot)
    output = Path(args["output_dir"]).expanduser().resolve() / uuid4().hex
    output.mkdir(parents=True)
    startup = Startup(output, args["planner"])
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([
        OpaqueFunction(function=setup, kwargs=dict(args=args, robot=robot, output=output, startup=startup)),
    ]))
    code = service.run()
    expected = ("Lockstep ROS horizon settled" if args["lockstep"] == "true"
                else "Duration reached")
    complete = (startup.shutdown_reason == expected and "simulation" in startup.starts
                and startup.exits == {"model": 0, "planner": 0, "bridge": 0})
    result = code or (0 if complete else 1)
    startup.log("session", "return", launch_code=code, exits=startup.exits, returncode=result)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
