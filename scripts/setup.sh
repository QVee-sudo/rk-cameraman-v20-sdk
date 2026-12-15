#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."

if [[ ! -f /opt/ros/humble/setup.bash ]] || ! command -v colcon >/dev/null; then
    printf '%s\n' '请先按 docs/sdk.md 安装 ROS 2 Humble、Nav2 和 colcon。' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash

if [[ ! -e .venv ]]; then
    if /usr/bin/python3 -c 'import ensurepip' >/dev/null 2>&1; then
        /usr/bin/python3 -m venv --system-site-packages .venv
    elif command -v virtualenv >/dev/null; then
        virtualenv --system-site-packages --python /usr/bin/python3 .venv
    else
        printf '%s\n' '请先安装 python3-venv，再创建工作站环境。' >&2
        exit 1
    fi
fi

.venv/bin/python - <<'PY'
from pathlib import Path
import re
import sys

if sys.version_info[:2] != (3, 10) or sys.base_prefix != "/usr" or sys.prefix == sys.base_prefix:
    raise SystemExit("根目录 .venv 需要使用 Ubuntu 系统的 Python 3.10，以匹配 ROS 2 Humble。")
config = Path(sys.prefix)/"pyvenv.cfg"
text = config.read_text()
updated = re.sub(r"(?im)^include-system-site-packages[ \t]*=[ \t]*false[ \t]*$",
                 "include-system-site-packages = true", text)
if updated != text:
    config.write_text(updated)
    print("已让现有 .venv 共用系统安装的 ROS 2 Python 包。")
PY
.venv/bin/python -c 'import rclpy, colcon_core'
# Humble 工作站的 colcon 与 Ubuntu 自带的 packaging 配套使用。
.venv/bin/python -m pip install 'setuptools==59.6.0'
.venv/bin/python -m pip install -e . 'Pillow>=9' 'opencv-python==4.12.0.88'
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
.venv/bin/python "$(command -v colcon)" build --base-paths ros2 --executor sequential --packages-up-to rk_cameraman_bringup
