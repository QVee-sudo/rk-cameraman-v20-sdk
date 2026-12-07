"""Start the V20 simulation and its Nav2 nodes in the current ROS domain."""

import argparse
from contextlib import ExitStack
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import mkdtemp
from time import monotonic, sleep

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
import yaml

from safety import GUIDED_STOP_HALF_WIDTH_M, command_limits, front_stop_m

HERE = Path(__file__).resolve().parent


def config(args, output):
    data = yaml.safe_load((HERE/"nav2.yaml").read_text())
    speed, yaw_rate = command_limits("guided", args.speed)
    planner = data["controller_server"]["ros__parameters"]["FollowPath"]
    planner.update(max_vel_x=speed, max_speed_xy=speed, max_vel_theta=yaw_rate,
                   acc_lim_x=.74, decel_lim_x=-.74, vx_samples=11,
                   forward_prune_distance=round(speed*planner["sim_time"]+.80, 2))
    costmap = data["local_costmap"]["local_costmap"]["ros__parameters"]
    extent = math.ceil(2*args.depth_range+1.)
    costmap.update(width=extent, height=extent)
    if speed > 1.45:
        costmap["resolution"] = .10
        planner.update(linear_granularity=.05, publish_evaluation=False)
    costmap["obstacles"]["marking"]["obstacle_max_range"] = args.depth_range
    costmap["obstacles"]["clearing"]["raytrace_max_range"] = args.depth_range
    stop = round(front_stop_m(speed), 3)
    half = GUIDED_STOP_HALF_WIDTH_M
    monitor = data["collision_monitor"]["ros__parameters"]
    monitor["front_stop"]["points"] = [stop, half, stop, -half, -.20, -half, -.20, half]
    path = output/"nav2.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return path


def launch(args, output, binaries):
    params = ["--ros-args", "--params-file", str(config(args, output))]
    world = args.world or ("follow_room" if args.scene == "follow-room" else "track")
    bridge = [sys.executable, str(HERE/"sim_bridge.py"), "--world", world, "--scene", args.scene,
              "--pace", "guided", "--nav-speed", str(args.speed), "--depth-range", str(args.depth_range),
              "--log", str(output/"simulation.csv")]
    if args.gimbal_rgb or args.scene == "follow-room":
        bridge += ["--gimbal-rgb"]
    commands = {
        "simulation": bridge,
        "avoidance": [sys.executable, str(HERE/"coordinator.py"), "--reference", "external",
                      "--pace", "guided", "--nav-speed", str(args.speed), "--log", str(output/"commands.csv")],
        "controller": [str(binaries["nav2_controller"]), *params, "-r", "cmd_vel:=/avoidance/cmd_vel_raw"],
        "monitor": [str(binaries["nav2_collision_monitor"]), *params],
        "lifecycle": [str(binaries["nav2_lifecycle_manager"]), *params],
    }
    if args.scene == "box":
        commands["avoidance"].append("--stop-corridor-clearance")
    if args.rviz:
        commands["rviz"] = [str(binaries["rviz2"]), "-d", str(HERE/"avoidance.rviz"),
                            "--ros-args", "-p", "use_sim_time:=true"]
    domain = os.environ["ROS_DOMAIN_ID"]
    (output/"run.json").write_text(json.dumps(dict(commands=commands, ros_domain_id=domain), indent=2)+"\n")
    print(f"V20 Nav2 · ROS_DOMAIN_ID={domain} · {output}", flush=True)

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    result = 0
    with ExitStack() as files:
        children = {}
        try:
            for name, command in commands.items():
                log = files.enter_context((output/f"{name}.log").open("w"))
                children[name] = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                                  start_new_session=True)
            until = monotonic()+args.duration if args.duration is not None else math.inf
            while monotonic() < until:
                exited = [(name, child.returncode) for name, child in children.items()
                          if child.poll() is not None]
                if exited:
                    result = 0 if exited == [("rviz", 0)] else 1
                    print(f"Processes ended: {exited}. Logs: {output}", file=sys.stderr)
                    break
                sleep(.2)
        except KeyboardInterrupt:
            pass
        finally:
            for child in children.values():
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
            deadline = monotonic()+3.
            for child in children.values():
                try:
                    child.wait(timeout=max(0., deadline-monotonic()))
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            (output/"exit.json").write_text(json.dumps(
                dict(exit_code=result, processes={name: child.returncode for name, child in children.items()}),
                indent=2
            )+"\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=("flat", "box", "wall", "follow-room"), default="box")
    parser.add_argument("--world", help="Optional SDK world or MJCF file")
    parser.add_argument("--speed", type=float, default=1.30, help="Simulated forward limit in m/s")
    parser.add_argument("--depth-range", type=float, help="Simulated depth cutoff in m")
    parser.add_argument("--gimbal-rgb", action="store_true", help="Publish RGB from a world with the gimbal camera")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--duration", type=float, help="Optional run duration in wall-clock seconds")
    parser.add_argument("--output", type=Path, help="New directory for runtime logs")
    args = parser.parse_args()
    if not 1. <= args.speed <= 3.:
        parser.error("--speed must be within 1 to 3 m/s")
    stop = front_stop_m(args.speed)
    if args.depth_range is None:
        args.depth_range = max(4.5, stop+1.5)
    if not max(2.5, stop+.30) <= args.depth_range <= 12.:
        parser.error("--depth-range must cover the forward stop region and be at most 12 m")
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0.):
        parser.error("--duration must be a positive number")

    packages = {"nav2_controller": "controller_server", "nav2_collision_monitor": "collision_monitor",
                "nav2_lifecycle_manager": "lifecycle_manager"}
    if args.rviz:
        packages["rviz2"] = "rviz2"
    binaries = {}
    for pkg, exe in packages.items():
        try:
            prefix = Path(get_package_prefix(pkg))
        except PackageNotFoundError:
            parser.error(f"ROS package {pkg} is unavailable. See the installation steps in README.md.")
        binary = prefix/"lib"/pkg/exe
        if not os.access(binary, os.X_OK):
            parser.error(f"Missing executable {binary}")
        binaries[pkg] = binary

    domain = os.environ.setdefault("ROS_DOMAIN_ID", "79")
    if not domain.isdecimal() or not 0 <= int(domain) <= 232:
        parser.error("ROS_DOMAIN_ID must be in 0–232")
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    os.environ.setdefault("MUJOCO_GL", "egl")
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("LP_NUM_THREADS", "2")
    lock = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp"))/f"v20-nav2-{os.getuid()}-{domain}.lock"
    with lock.open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error(f"ROS domain {domain} already has a V20 navigation stack")
        if args.output is None:
            output = Path(mkdtemp(prefix="v20-nav2-"))
        else:
            output = args.output.resolve()
            output.mkdir(parents=True, exist_ok=False)
        return launch(args, output, binaries)


if __name__ == "__main__":
    sys.exit(main())
