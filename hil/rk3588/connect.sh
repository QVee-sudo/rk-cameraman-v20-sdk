#!/usr/bin/env bash
# 工作站使用已选中的 ADB 设备。只移除本次成功建立的转发。
set -eo pipefail
cd "$(dirname "$0")"
serial=$(adb get-serialno)
ports=()
cleanup() {
    for port in "${ports[@]}"; do
        adb -s "$serial" forward --remove "tcp:$port" || true
    done
}
trap cleanup EXIT
for port in 19423 19425 19427 19429; do
    adb -s "$serial" forward --no-rebind "tcp:$port" "tcp:$((port-1))"
    ports+=("$port")
done
export ROS_LOCALHOST_ONLY=1
python workstation.py --output "${1:-$HOME/cameraman/$(date +%Y%m%d-%H%M%S)}"
