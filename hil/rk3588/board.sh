#!/usr/bin/env bash
# 板上运行。每次使用独立目录，子进程退出后回收本次会话。
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
: "${RKNN_MODEL_DIR:?指定四个 RKNN 模型所在的绝对路径}"
: "${RKNN_LIB:?指定 RKNN Runtime 所在的绝对路径}"
export RKNN_MODEL_DIR RK_CAMERAMAN_PLATFORM=rk3588 RK_CAMERAMAN_HIL=1
export LD_LIBRARY_PATH="$RKNN_LIB:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$here:${PYTHONPATH:-}"
export CYCLONEDDS_URI="file://$here/dds.xml" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
export V20_RKNN_CORE_MASK=7 V20_RKNN_TRANSFORMER_CORE_MASK=1
taskset -pc 4-7 $$ >/dev/null
session=$(mktemp -d "${TMPDIR:-/tmp}/cameraman.XXXXXXXX")
echo "日志 $session"
cd "$session"
mkdir follow
export CAMERAMAN_MODEL_SOCKET="$session/model.sock"
cp "$here/profile.yaml" follow/profile.yaml
python3 - <<'PY'
from pathlib import Path
from rk_cameraman_follow.configuration import config_id,load_profile
import uuid,json
context=dict(session="follow",boot=uuid.uuid4().hex,epoch=1,config=config_id(load_profile("follow/profile.yaml")))
Path("follow/context.json").write_text(json.dumps(context))
PY
pids=()
finish() {
    trap - EXIT INT TERM
    # 先给收到 EOF 的连接与深度线程留出退出时间。
    sleep 0.5
    for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
    for pid in "${pids[@]}"; do wait "$pid" || true; done
}
trap finish EXIT
trap 'exit 130' INT TERM
start() {
    local log=$1
    shift
    env --default-signal=INT "$@" >"$log" 2>&1 &
    pids+=("$!")
}
ready() {
    for i in {1..180}; do
        if [[ -e $1 ]]; then return; fi
        kill -0 "${pids[-1]}" || return 1
        sleep 0.1
    done
    echo "就绪超时 $1" >&2
    return 1
}
start model.log python3 "$here/inference.py" --out "$PWD/follow/model" --image-root "$PWD"
ready "$CAMERAMAN_MODEL_SOCKET"
follow=$(python3 -c 'from ament_index_python.packages import get_package_prefix; print(get_package_prefix("rk_cameraman_follow"))')/lib/rk_cameraman_follow
args=(--config "$PWD/follow/profile.yaml" --context "$PWD/follow/context.json")
start planner.log taskset -c 4-7 "$follow/follow_planner" "${args[@]}" --out "$PWD/follow"
ready follow/planner.ready
start adapter.log taskset -c 4-7 "$follow/follow_bridge" "${args[@]}" --log "$PWD/follow/adapter.csv" --ready-file "$PWD/follow/follow.ready"
ready follow/follow.ready
start nav.log python3 "$here/navigation.py"
start depth.log python3 "$here/depth.py" 3 640 352
start bridge.log python3 "$here/bridge.py"
for i in {1..200};do
    if grep -Eq 'Failed to bring up|Failed to create controller' nav.log; then
        echo "Nav2 加载失败，请检查 $session/nav.log" >&2
        exit 1
    fi
    if grep -q '^ready' bridge.log && grep -q '^ready' depth.log; then
        echo "板端通信就绪，等待仿真时钟及传感器"
        wait -n
        exit
    fi
    sleep 0.1
done
echo "连接准备超时，请检查 $session" >&2
exit 1
