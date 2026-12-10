# Linux服务器部署与运行

当前提供MuJoCo/ROS跟随集成源码和有界演示。部署者须先准备ROS、模型环境和权重；仓库不是包含全部外部模型的一键部署镜像。当前范围为单人、低速、服务器锁步仿真，不包括实车和无人值守生产服务。

## 环境

| 部分 | 依赖 |
|---|---|
| SDK / ROS | Ubuntu22.04系统Python3.10、ROS2 Humble、Nav2、colcon及编译工具 |
| 仿真 | MuJoCo3.3.7，Python依赖按[`setup.cfg`](../setup.cfg)安装 |
| 拍摄核心 | Node22+ |
| 无窗口渲染 | OSMesa，设置`MUJOCO_GL=osmesa`；其他方式另行验证 |
| 视觉模型 | 独立Torch/OpenCV环境、YOLO/STARK源码和匹配权重，由部署者提供 |

ROS系统依赖安装见[SDK安装说明](sdk.md#安装与运行)。从仓库根目录执行：

```bash
./scripts/setup.sh
source /opt/ros/humble/setup.bash
source .venv/bin/activate
colcon build --base-paths ros2/rk_cameraman_follow_interfaces
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
export MUJOCO_GL=osmesa
export CAMERAMAN_NODE="$(command -v node)"
export PYTHONPATH="$PWD/src:$PWD/ros2/rk_cameraman_nav2:$PWD/ros2/rk_cameraman_visual_follow:$PYTHONPATH"
```

`setup.sh`安装SDK并构建原导航/视觉ROS包；共同消息包需要上面的显式构建。不要把模型环境PYTHONPATH带进ROS/SDK进程。

## 模型提供器

权重不在Git仓库，也不会自动下载。按[`model-runtime.example.json`](../examples/camp_ros/model-runtime.example.json)填写模型Python、原环境、STARK源码、YOLO/STARK权重路径和本机GPU选择。权重/配置须与[`frozen/MODEL-READY.json`](../src/adapters/vision/camp-ros/frozen/MODEL-READY.json)匹配，不应沿用其他服务器的默认GPU UUID。

为SDK和模型各自设置资源/时限，确保异常时回收全部自有子进程。以下是应用命令，不代替部署层systemd/容器管理。每次运行使用新输出和独立ROS域，工作目录应足够短以满足Unix socket路径上限。

两个终端均加载上面的SDK/ROS环境，设置同一组值（占位路径须替换）：

```bash
export REPO="$PWD"
export WORK=/absolute/fresh/work
export RUN=normal-new
export RUNTIME=/absolute/model-runtime.json
export ROS_DOMAIN_ID=188
export ROS_LOCALHOST_ONLY=1
export CAMERAMAN_MODEL_SOCKET="$WORK/model.sock"
mkdir -p "$WORK/runs" "$WORK/models"
```

终端A启动现有中继；它按runtime启动独立模型Python，不在SDK Python内加载Torch：

```bash
python -B src/adapters/mujoco/camp/model_relay.py \
  --payload "$REPO" --work "$WORK" \
  --out "$WORK/models/$RUN" --runtime "$RUNTIME"
```

确认`$WORK/models/$RUN/MODEL-LOADED.json`和socket已生成，且中继仍在运行，再启动终端B。兼容文件`READY.json`此时仅表示权重已加载，不表示推理已进入时限。

共同入口会在推进物理和启动控制节点之前，用初始公开RGB显式执行两轮YOLO检测、STARK模板初始化及搜索。共8次网络前向、1次图像解码，单独计费；第二轮完整调用须在原有800ms观测预算内，否则启动失败且不下发运动。完成后清空跟踪状态，正式观测仍使用新的采集时间与检测结果。检查`INFERENCE-STARTUP.json`及模型侧`provider/WARMUP.json`；预热耗时不能当作端到端控制耗时，也不保证之后每帧都及时。

## 当前共同入口

```bash
python -B examples/unified_follow/run.py \
  --sdk "$REPO" --out "$WORK/runs/$RUN" \
  --scheme rgb_2d --scenario normal
```

- `scheme`为`rgb_2d`或`native_depth`，选择目标生成后端。
- `scenario`为`normal`、`app-crash`或`guard-crash`。后两者故意终止相应角色，只能用于受控测试；守卫崩溃完整当前链路尚待验证。
- 默认14秒仿真、10秒请求停止；墙钟可能因推理/渲染较长，不是实时性能指标。
- `--out`须是新目录，且位于中继`--work/runs`下；此入口不自动启动中继。
- 二维目标生成不读主体深度，共同导航仍用深度避障；两方案共用YOLO/STARK。

结束后检查`RESULT.json`、各子进程退出和模型中继的实际关闭。close回复不等于进程退出，零速请求不等于物理停稳。模型关闭已有超时限制，部署层须能有界清理，不能留旧实例继续发布。

`VISION.jsonl`记录排队、请求准备、模型往返、模型执行与结果后处理时间；`VISION-HEALTH.json`记录首份正式结果是否及时和过期帧数。过期结果继续丢弃，并输出`VISION_STALE`警告，不改写采集时间或放宽期限。该诊断不替代TF、导航和执行回执检查。

`ros2/unified_follow.launch.py`仅组合应用/守卫/导航包装器，要求SDK、原Nav2及模型服务已准备；不是完整bringup，不安装依赖。

## 输出和可视化

运行目录包括`RESULT.json`、`SERIES.json`、`CAPTURES.jsonl`、`FEEDBACK.json`、SDK门记录、节点日志及`public/`中的RGB/深度/总览。物理真值用于评价，不应作公开视觉输入。

已有录制和对应审计可用[`tools/experiment-viewer`](../tools/experiment-viewer)导出只读回放：

```bash
python tools/experiment-viewer/export_p28.py \
  --source /absolute/recordings --runs native-final rgb-final \
  --out /absolute/fresh/report
node tools/experiment-viewer/serve.mjs --dir /absolute/fresh/report --port 18100
```

导出器要求`recordings/evidence/<run>`和`recordings/reviews/<run>.json`存在且审计通过，不能直接把任意输出当作已审计录制。工具不重新推理或控制机器人；预览只绑定本机。录制、完整报告和模型文件不提交Git。

## 兼容入口

| 入口 | 用途 | 基本参数 |
|---|---|---|
| `examples/camp_ros/run.py` | 较早露营接入，包含中继启动 | `--work NEW --runtime FILE --run NEW --scenario normal或vision-outage` |
| `examples/camp_control/run.py` | JSON运动请求、守卫与反馈 | `--work NEW --runtime FILE --run NEW --scenario normal或app-crash或guard-crash` |

兼容入口不与共同入口并行运行；便利启动器和launch组合入口不表示所有环境/故障方式均已完整验收。

`python -B examples/camp_ros/verify.py`仅检查Python语法和字面量Node相对导入，不启动ROS/模型/仿真，也不代表部署成功。接口和参数见[ROS说明](unified-follow-ros.md)，限制见[工程TODO](unified-follow-backlog.md)。
