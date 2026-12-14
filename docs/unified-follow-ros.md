# 跟随链路与ROS接口

安装和启动见[部署说明](deployment.md)，底层接口见[SDK参考](sdk.md)。本页描述`examples/unified_follow/run.py`使用的共同链路。

```text
相机 / 里程计 / IMU / 云台编码器
 → StateSample / CaptureSample → 一种目标生成方案 → MotionReference
 → 独立守卫 → Nav2导航候选 → 短时MotionPermit → SDK最终门 → 底盘/云台
                                                ↓
                            ExecutionFeedback → 守卫/目标应用
```

## 方案和职责

`rgb_2d`根据人物的画面位置和尺度生成参考，不读取主体深度。`native_depth`沿用三维目标生成入口，旧配置省略 `ranging_backend` 时仍使用原生深度。新配置也可选身高先验或实验性学习测距，见[三种主体测距的启动与关闭](subject-ranging.md)。非原生测距无效时不回退到原生深度。两种入口共用公开 YOLO/STARK 框、导航、守卫和反馈，Nav2 仍使用导航深度避障。

底盘控制、状态估计和 Nav2 由现有 SDK 提供。共同入口未接入 YOLOv6/SparseTrack。零速请求不等于车辆立即停稳。

## 配置与时钟

配置见[`server_lockstep.yaml`](../config/follow_runtime/server_lockstep.yaml)。启动时选择`scheme`，ROS参数启动后只读；有效配置SHA作为`config_id`。切换方案或期限时应停止旧实例，用新session/boot/epoch启动。

| 参数/处理节拍 | 当前配置 | 用途 |
|---|---:|---|
| 相机 / 二维目标 / 原生核心 | 15 / 5 / 60Hz | 按各自节拍处理 |
| 导航 / 许可守卫 | 20 / 100Hz | 生成和审核候选 |
| 观测年龄 | 仿真300ms、墙钟800ms | 从原采集时间计算，重发不续命 |
| 参考有效期 | 仿真最多600ms、墙钟800ms | 同时受观测和原算法期限约束 |
| 执行许可 | 最多150ms | 不得越过父参考期限 |
| 候选 / 反馈新鲜度 | 墙钟150 / 250ms | 超时不允许继续运动 |
| 状态 / 时钟新鲜度 | 仿真100ms / 墙钟250ms | 无效或过期则停止授权 |
| 低速包络 | 0.20m/s、0.35rad/s | 仿真集成限制 |

该profile面向服务器锁步仿真。原生核心内部视觉200ms、里程计150ms、IMU120ms期限仍生效，外层配置不能放宽它们。频率不等于端到端硬实时保证，板端参数需要另测。

仿真时间使用ROS `/clock`与Header.stamp；墙钟期限使用同主机单调时间。不同机器的单调时间不能直接相减。

## 消息输入输出

自定义类型位于[`rk_cameraman_follow_interfaces/msg`](../ros2/rk_cameraman_follow_interfaces/msg)，均绑定`RunContext`中的session、boot、epoch、config_id。

| Topic / 类型 | 发布者 → 接收者 | 主要内容 |
|---|---|---|
| `/follow/state` / `StateSample` | SDK → 应用 | 同拍估计里程计、IMU、关节、有效性、源序号和时间 |
| `/follow/capture` / `CaptureSample` | SDK → 应用 | 同拍RGB、深度、K、状态和capture_id；二维后端不读取深度数值 |
| `/follow/reference` / `MotionReference` | 唯一目标应用 → 守卫 | odom路径、速度上限、云台目标、原采集/生成/到期时间 |
| `/follow/accepted_reference` | 守卫 → 导航包装器 | 审核通过的参考及身份 |
| `/avoidance/reference_path`、`reference_speed_limit` | 守卫 → 原Nav2 | 标准Path / SpeedLimit |
| `/follow/candidate` / `CandidateVelocity` | 导航包装器 → 守卫 | 候选v/ω、request_id、参考stamp、生成时间 |
| `/follow/permit` / `MotionPermit` | 守卫 → SDK门 | 参考hash、父期限、双时钟短许可 |
| `/follow/sdk_feedback` / `ExecutionFeedback` | SDK → 守卫/应用 | 实际下发值、估计运动状态、检查原因和请求身份 |
| `/follow/execution_feedback` | 守卫 → 应用/记录器 | 已接受、等待、执行中、停止中、停稳或未知 |

接受不等于执行成功。许可/反馈不匹配、源过期、时钟倒拨或context不一致时，不得沿用旧授权。标准Path用于导航；`path_xyyaw`是逐点对应的审计表示，用于稳定计算hash，不是另一套导航输入。

ROS负责类型、发布订阅、QoS队列、参数、仿真时钟和TF；守卫负责业务有效期、父子授权、停止、重置和反馈匹配。模型内部仍使用UNIX socket RPC，Node核心使用stdio。

## 输入状态与兼容入口

[`src/interfaces/sensor-input`](../src/interfaces/sensor-input)提供有界队列和最新有效状态，保留源序号、采样时间、有效性和年龄；最新状态不代替积分/滤波需要的完整历史。视觉异步处理，待处理区只保留最新一帧，处理结束不能刷新旧采集时间。

`examples/camp_ros/run.py`和`examples/camp_control/run.py`保留较早接入。前者直接发布导航参考，后者使用JSON运动请求/守卫；新接入优先使用共同类型化入口，不能同时启动多套目标发布者或守卫。兼容入口参数见[部署说明](deployment.md#兼容入口)。

实现阅读顺序：`configuration.py` → `application.py` → `guard.py` → `coordinator.py` → `bridge.py`，位于[`src/adapters/ros2/unified_follow`](../src/adapters/ros2/unified_follow)。缺口见[工程TODO](unified-follow-backlog.md)和[算法TODO](algorithm-backlog.md)。
