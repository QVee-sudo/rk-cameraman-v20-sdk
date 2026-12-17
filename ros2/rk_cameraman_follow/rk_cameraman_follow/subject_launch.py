"""沿用原 bringup，仅替换跟拍规划进程。

加载 ROS 和当前工作区环境后运行：
python3 -B -m rk_cameraman_follow.subject_launch viewer:=false
"""

from importlib.util import find_spec
import json
import os
from pathlib import Path
import shlex
import sys


_ENTRY = "rk_cameraman_follow.subject_launch"
_PLANNER = "rk_cameraman_follow.subject_node"
_EXEC = "--exec-subject-planner"
_OPTIONS = ["--config", "--context", "--out"]


def launch_command(arguments):
    if find_spec(_PLANNER) is None:
        raise SystemExit(f"Missing {_PLANNER}. Build and source the current workspace.")
    if any(arg.startswith("--launch-prefix") for arg in arguments):
        raise SystemExit("The subject launcher owns the planner prefix and filter.")
    prefix = shlex.join([sys.executable, "-B", "-m", _ENTRY, _EXEC])
    return [
        "ros2", "launch", "--launch-prefix", prefix, "--launch-prefix-filter", "^follow_planner$",
        "rk_cameraman_bringup", "bringup.launch.py", *arguments,
    ]


def planner_command(arguments):
    if not arguments:
        raise SystemExit("Missing follow_planner executable.")
    original = Path(arguments[0])
    if original.name != "follow_planner" or original.parent.name != "rk_cameraman_follow":
        raise SystemExit("Unexpected executable. Refusing to replace it.")
    args = arguments[1:]
    if (len(args) < 6 or args[:6:2] != _OPTIONS
            or any(not value or value.startswith("--") for value in args[1:6:2])
            or any(arg.partition("=")[0] in _OPTIONS for arg in args[6:])):
        raise SystemExit("Expected follow_planner --config FILE --context FILE --out DIR.")
    if not os.environ.get("CAMERAMAN_MODEL_SOCKET", "").strip():
        raise SystemExit("Missing CAMERAMAN_MODEL_SOCKET.")
    return [sys.executable, "-B", "-m", _PLANNER, *args]


def main():
    args = sys.argv[1:]
    if args[:1] == [_EXEC]:
        command = planner_command(args[1:])
        print("PLANNER_EXEC", json.dumps({"original": args[1], "exec": command}), flush=True)
        os.execv(sys.executable, command)
    else:
        command = launch_command(args)
        os.execvp(command[0], command)


if __name__ == "__main__":
    main()
