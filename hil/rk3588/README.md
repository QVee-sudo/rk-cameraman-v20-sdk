# RK3588 视觉与导航在环

工作站运行 MuJoCo、RGB 和深度渲染、120 Hz 运控与监控界面。板端运行 RKNN2 人物检测与跟踪、二维跟拍参考、点云处理、局部地图、DWB 和碰撞监控。两端用 ADB 转发，ROS 2 发现范围限制在各自本机。仅用于仿真。

| 数据 | 规格 |
|---|---|
| 工作站 → 板端 | RGB 320 × 240，15 Hz。深度源 640 × 540，全视场重采样到 640 × 352，UINT16 毫米，10 Hz。另传仿真时钟、里程计、TF、关节和恢复状态 |
| 板端 → 工作站 | 底盘与云台指令、局部地图、轨迹、状态、CPU 和内存。NPU 负载依赖板端可读的内核接口 |
| 板端调度 | 在环业务允许使用 CPU4–7（A76），不独占核心，不改变调频策略。地图 5 cm，规划设定 20 Hz |
| 参考时效 | 参考更新设定 10 Hz。接收时检查观测时效和顺序，同一观测不能续期。路径最迟在签发后 600 ms 仿真时间或 800 ms 墙钟时间失效，撤销即时生效 |

## 板端

使用 ARM64 Linux，ROS 2 Humble、Cyclone DDS、Nav2 与 DWB 1.1.20，Python 3.10、NumPy、SciPy、OpenCV、PyYAML，C/C++ 编译工具及 taskset。板端需能访问 NPU。使用与模型匹配的 RKNN Runtime 和头文件。

以下目录通过环境变量指定，均使用绝对路径。模型和厂商运行库单独部署。

- `RKNN_INCLUDE` 包含 `rknn_api.h`。
- `RKNN_LIB` 包含 `librknnrt.so`。
- `RKNN_MODEL_DIR` 包含 `yolo_logits.rknn`、`stark_backbone_128.rknn`、`stark_backbone_320.rknn`、`stark_transformer.rknn`。使用已适配的 CNN INT8 与 Transformer FP16 模型，输入输出规格见 `vision.py`。

在源码根目录构建。仅使用仿真桥的深度投影模块，板端无需安装 MuJoCo。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2 --executor sequential --packages-select \
  rk_cameraman_interfaces rk_cameraman_follow_interfaces rk_cameraman_follow \
  rk_cameraman_dwb_critics rk_cameraman_nav2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/local_setup.bash
export PYTHONPATH="$PWD/ros2/rk_cameraman_sim_bridge:$PYTHONPATH"
bash hil/rk3588/build.sh
bash hil/rk3588/board.sh
```

终端显示会话目录与通信就绪提示后启动工作站。通信就绪仅表明端口已监听。规划状态见会话目录的 `commands.csv`，节点启动错误见 `nav.log`。使用隔离根文件系统时，ADB 转发终点须能访问板上回环端口。

## 工作站

先按[安装说明](../../docs/sdk.md)构建工作站环境，安装 adb。多设备时设置 `ANDROID_SERIAL`。在源码根目录运行，输出目录必须尚不存在。

```bash
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
bash hil/rk3588/connect.sh
```

默认显示人物遥控和性能面板。使用 `WORLD=big_spring_park_dense` 切换场景。无窗口复跑可执行以下命令，每次复跑需先重新启动板端会话。

```bash
HEADLESS=1 PERSON_SCRIPT=zigzag PERSON_SPEED=2 SECONDS_SIM=28 bash hil/rk3588/connect.sh
```

工作站 TCP 19423、19425、19427、19429 分别转发到板端 19422、19424、19426、19428。关闭工作站后脚本释放自己建立的转发。默认日志目录为 `~/cameraman/时间戳`，包含运动、深度和监控采样。深度回执计时到板端收帧，点云发布另行计时。

## 在环计算路径

- `board.sh` 仅对本次在环会话设置 `RK_CAMERAMAN_HIL=1`。工作站仍使用 ROS 2 默认执行器。板端通信桥、跟拍节点和局部导航各在单线程内复用固定的等待集合。普通订阅、定时器直接处理同步回调，Action 和服务沿用 Humble 的任务机制。QoS 诊断按约 100 ms 间隔加入等待集合，不改变消息 QoS。
- 该执行器依赖已验证的 Humble 内部接口。若缺少所检查的任务接口或节点带自定义唤醒条件，回退到标准执行器。仅适用于启动前完成订阅、定时器和服务创建的节点。更换 ROS 2 版本或增加运行中创建的实体时，需重新验证。
- 深度投影在 `floor.so` 内完成平面拟合和两轮残差筛选。退化、临界或超出范围的样本交给原 NumPy 计算。更新后重新执行 `bash hil/rk3588/build.sh`。
- 路径距离场跳过没有种子点的水平传播，保留整幅地图及原有 DWB 评分、制动和碰撞检查。未改变跟拍接口和底盘控制参数。
