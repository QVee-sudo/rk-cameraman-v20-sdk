# RK-Cameraman V20 更新日志

## 2026-12-15 · 视觉跟随、局部避障与罗马庭院

**联调分支为 `feature/visual-follow-v1`。** 本轮更新集中在跟随转向、绕障和轻微失衡后的视角恢复。新增的罗马庭院可作为大家共同的 MuJoCo 测试场景。

### 这次能看到哪些变化

| 场景 | 更新后的表现 |
| --- | --- |
| 人物横移、短暂漏检 | 更早调整车头朝向。目标已稳定确认且前方通畅时，单帧漏检可短时沿用上一条有效参考 |
| 绕过箱体或穿过窄门 | DWB 在选择轨迹时就检查制动空间，绕行中优先接续仍然可走的路径。确认窄道可通行后，以不超过 0.80 m/s 的线速指令通过 |
| 轻微失衡、底盘接管 | 云台保持接管时的角度，RGB 继续发布。底盘站稳后，上层重新确认目标再恢复跟随 |
| 三视图联调 | `viewer:=true` 同屏显示三维仿真、云台 RGB、Nav2 局部代价地图和三条路径。[实跑截图与启动命令](README.md#三视图联调) |
| 深度感知 | 机身固定深度相机使用实机校正内参，云台转动时仍观察车头前方 |
| 统一测试场地 | 新增 [罗马庭院](maps/mujoco/courtyard/README.md)，包含花池、窄通道和台阶。高斯场景已离线烘焙，运行时无需额外渲染器 |

### 接入前请先看这里

1. **更新后重新构建。** 这次新增 C++ 插件与 ROS 2 消息。首次使用请先按 [SDK 安装说明](docs/sdk.md#安装与运行) 准备依赖。已有工作区在仓库根目录执行下列命令。
2. **外部跟拍应用单独启动。** 使用 `reference:=external_limited` 时，上游发送相同 `odom` 时间戳的路径和正速度上限。只有庭院、人物和导航时，底盘会等待上游指令。模型权重与外部应用未随本次更新分发。
3. **先用仿真检查接口。** 庭院花池、1.10 m 门洞和营地树缝各复跑通过一次。此前的 0.95 m 门洞测试未通过，多障碍追赶仍可能减速。本轮未验证实机或 RK3588。

```bash
git switch feature/visual-follow-v1 &&
git pull --ff-only origin feature/visual-follow-v1 &&
./scripts/setup.sh &&
source /opt/ros/humble/setup.bash &&
source .venv/bin/activate &&
source install/local_setup.bash
```

[庭院启动与人物遥控](maps/mujoco/courtyard/README.md) · [上游轨迹与速度接口](ros2/rk_cameraman_nav2/README.md#轨迹契约) · [内置视觉跟随示例](ros2/rk_cameraman_visual_follow/README.md)

---

### 一、云台恢复、窄道与庭院

#### 1. 轻微失衡后保留相机视角

**原现象。** 庭院人工验收末段，机器人在 75.675 s 触发平衡接管，估计倾角 20.16°。人物当时停在原地，云台朝侧面约 −60°。旧逻辑把云台随底盘一起置为中性目标，并在里程计无效期间停止发布 RGB。恢复后的第一帧朝向正前方，人物已经出画，上层持续报告 `TARGET_LOST`。

**改动。** 保留原有 20° 保护阈值。进入 `balance` 时，若估计倾角不超过 35°，用两轴编码器读数锁存当前云台目标。平衡接管和零速交接期间保持该关节角，继续发布云台 RGB、相机内参、关节状态和相机相对机身的变换。超过 35°、转入实际起身或中止恢复会撤销保持。

**控制权。** 接管期间暂停导航里程计和机身深度更新，旧底盘、云台指令失效。站稳后经过 `neutral` 零速交接，等待新观测和新指令。视角保持只约束云台关节，机身本身仍可能转动。目标识别和重新确认由上层执行。

| 同一庭院事件 | 人工原包 | 修复后复验 |
| --- | ---: | ---: |
| 触发平衡接管 | 75.675 s | 75.675 s |
| 交还底盘控制权 | 77.400 s | 77.425 s |
| 接管期间发布的 RGB 帧 | 0 | 26 |
| 末段相邻图像最大间隔 | 1.733 s | 0.067 s |
| 交还时云台偏航 | +0.04° | −60.36° |
| 交还后第一条有效前进请求 | 至 82.33 s 未恢复 | 77.792 s，距交还约 0.37 s |

复验按 120 Hz 重放原指令直至触发，随后由本机外部视觉应用和导航闭环接管。触发前估计倾角逐拍一致。修复后接管期间云台偏航相对起点最多偏离 0.90°。上层在第 3 帧确认人物，图像时刻为 77.667 s，结果到达时刻为 77.717 s。这里统计的是指令恢复，实际加速还需时间。该事件没有执行倒地起身，不能据此推断所有跌倒、遮挡或多人换位后都能找回目标。

[恢复逻辑](src/rk_cameraman_sim/control/recovery.py) · [仿真桥与传感器发布](ros2/rk_cameraman_sim_bridge/rk_cameraman_sim_bridge/mujoco_bridge.py) · [交接回归](ros2/rk_cameraman_sim_bridge/test/test_navigation_recovery.py)

#### 2. 窄通道判定与低速通过

- **原问题。** 常规前进监控区和绕行余量适合开阔空间，树缝、门洞和两座花池之间可能容得下车体，却容不下常规监控区。仅缩小膨胀层也无法改变点云停车区。
- **选路。** 新增 `PASSAGE`。在已观测栅格中沿参考方向寻找连续的穿行路线。横向余量按 `0.38 m + 栅格边长 / √2 + 0.04 m` 计算。通道需要能够接回常规区域，或在当前前视段内持续可通行。只看到入口、出口已封闭或处于未知区时不能据此强行驶入。前视范围之外仍可能有障碍。
- **退出与选侧。** 跟随中已进入余量区时，允许沿横向空间逐渐增大的方向低速退出。通道居中的横向偏移不写入下一处障碍的选侧偏好。窄道两端都要重新检查路径。
- **限速。** 引导端把线速上限收至 0.80 m/s，上层请求更低时保留更低值。修复了内置视觉规划器已选出 `PASSAGE` 却仍发布 1.30 m/s 上限的问题。
- **监控。** 前向、原地转动、窄道三种 Collision Monitor 配置并行检查同一条原始指令，协调器按状态选用一份结果。导航自己识别为窄道、正向请求不超过 0.80 m/s 且估计平移速度不超过 1.00 m/s 时，才可选择半宽 0.38 m 的窄道区。其余前进仍用常规区域。
- **入口差异。** `reference:=external_limited` 由导航生成局部引导，能选择窄道监控区。`reference:=visual` 在上游规划，传入的标准 `Path` 和 `SpeedLimit` 不含通道类别，保留常规前向监控。两条入口都遵守窄道速度上限。

[局部引导](ros2/rk_cameraman_nav2/rk_cameraman_nav2/local_path_guide.py) · [监控与限速](ros2/rk_cameraman_nav2/rk_cameraman_nav2/velocity_safety.py) · [内置视觉发布](ros2/rk_cameraman_visual_follow/rk_cameraman_visual_follow/follow_ros.py) · [窄道回归](ros2/rk_cameraman_nav2/test/test_passage.py)

#### 3. 新增罗马庭院与人工验收支持

- 新增 22 m × 16 m 庭院，包含 10 座花池、1.20 m 开口、台阶和外围墙。花池的可见几何、深度与碰撞使用同一组形状。遥控人物只考虑与自身有高度交叠的障碍盒，避免高处树冠和屋檐封住脚下通道。录包增加窄道监控输出。
- 建筑和地面取自 David Fletcher 的高斯场景，离线烘焙为贴图。运行时由 MuJoCo 绘制，不需要原始高斯文件和额外渲染器。墙上的拱廊是背景。保留 CC BY 4.0 署名及改动说明。
- 此次提供庭院生成器和贴图。本地修正营地、原始录包、测试辅助脚本及模型服务未打入仓库。移动工程目录后重新生成 XML。

[场景来源、许可与启动命令](maps/mujoco/courtyard/README.md) · [地图目录](maps/README.md)

### 二、局部规划、跟随和底盘控制

以下变化与上一版视觉分支 `795e7ae` 对比。

#### 4. DWB 采样与轨迹评分

新增 [rk_cameraman_dwb_critics](ros2/rk_cameraman_dwb_critics/critics.xml) C++ 插件包。Controller Server 仍以 20 Hz 运行，前进预测时域为 1.7 s。`external_limited` 模式的前进采样为 21 个线速档 × 17 个偏航档，实际合法候选数受限速、碰撞和评分提前终止影响。

| 模块 | 做了什么 | 生效条件 |
| --- | --- | --- |
| `LateralAwareTrajectoryGenerator` | 速度比例只收紧平移速度，按实速和候选线速计算各自可用偏航，低速仍能转向 | `FollowPath` 和 `Align` |
| `BrakingCritic` | 在评分阶段排除来不及停车的前进候选，减速时仍检查当前余速 | `FollowPath` |
| `PathCurvatureCritic` | 结合近处路径曲率和航向偏差，改善弯道贴线 | `external_limited` |
| `FollowSpeedCritic` | 在可行候选中优先选择接近期望跟随速度的轨迹 | `external_limited` |
| `VisualTrackingCritic` | 结合视线、视线角速度、云台余量和图像边界，评估 0.45 s 后的出画风险 | `external_limited` 且有有效的 `/visual_follow/bearing` |

可选消息 [VisualBearing](ros2/rk_cameraman_dwb_critics/msg/VisualBearing.msg) 使用 `odom` 坐标系和图像时戳。缺失、无效或超过 0.30 s 时视觉评分为零。只发路径和限速仍可运行。内置视觉节点不会自动提供这条外部观测。

#### 5. 制动距离和速度到底由谁限制

| 项目 | 上一版 `795e7ae` | 本次更新 |
| --- | --- | --- |
| 常规前进制动检查 | 协调器检查已选指令 | DWB 逐条检查候选，允许在同一周期选择更慢或转向的候选 |
| 3.0 m/s 对应规划参考 | 旧表 8.00 m | 前进候选基值 5.90 m，另加 0.15 s 前视，同速约 6.35 m |
| 对正时余速 | 与前向检查共用旧表 | 仍独立核对实速和转向扫掠，3.0 m/s 基值 6.85 m，按条件可能扩大 |
| `guided` 默认线速 / 偏航上限 | 1.30 m/s、0.35 rad/s | 1.30 m/s、0.80 rad/s，可显式设偏航上限至 1.20 rad/s |
| 局部代价地图发布 | 5 Hz | 10 Hz，地图内部更新 20 Hz |
| 机身固定深度 | 160×120、10 Hz，65° 标称垂直视场 | 160×120、10 Hz，使用实机左目校正投影缩放 |

前进检查取 `max(实速查表距离, 候选速度查表距离 + 0.15 s × 候选速度)`。预测段不够长时沿末端切线延伸检查。表值包含规划余量，不能当成物理实测停车距离。3.0 m/s 配置下仍可因观测前视取到 8 m，默认深度量程 9.5 m。这两个数描述观测覆盖范围。

- 侧向加速度约束为 1.6 m/s²。3 m/s 行驶时可用偏航约 0.53 rad/s，1.20 rad/s 是低速时可用的配置上限。`FollowPath` 纵向加减速采样限制保留 ±0.74 m/s²。
- 协调器仍负责路径与限速配对、转向扫掠、监控回执、时效和恢复切换。Collision Monitor 直接检查近场点云。常规前进不再由协调器重复逐条执行同一套制动评分。
- 常规监控区向前 0.57 m、向后 0.20 m。速度配置高于 1 m/s 时半宽 0.60 m，其余为 0.38 m。纯转向且实速不超过 0.02 m/s 时可选足迹外接圆加 3 cm 的区域。接近障碍时仍可能停车。

[参数生成](ros2/rk_cameraman_nav2/rk_cameraman_nav2/bringup.py) · [制动筛选](ros2/rk_cameraman_dwb_critics/braking_critic.cpp) · [最终裁决](ros2/rk_cameraman_nav2/rk_cameraman_nav2/avoidance_coordinator.py)

#### 6. 绕行、对正与受阻恢复

- **路径接续。** 从当前轮轴附近裁掉已走过的参考段。上游刷新时优先复核仍然可行的绕行段，并结合实速、曲率、视线方向和剩余可见区域更新出口。长参考在出弯后可接回原路径。
- **同侧偏好。** 在两侧都存在可行路线时减少左右反复切换。每次仍检查当前地图，原侧不可行可以换侧。局部引导使用八邻域 Dijkstra 栅格搜索，不绑定箱体、树木或特定地图坐标。通道居中、裁剪和局部退出不新增选侧偏好。
- **几何余量。** 几何检查从实占格 `100` 计算，避免把内切膨胀代价 `99` 再当作实体边缘加一遍车宽。DWB 仍保留足迹和障碍代价检查，膨胀半径保留 0.32 m。
- **前进转对正。** 对正目标可跟随当前轮轴更新。`Align` 的位置容差从 0.11 m 调到 0.24 m，角加减速度采样上限从 1.5 调到 2.4 rad/s²。对正使用 0.35 s 预测窗口、31 个偏航采样。行驶控制器仍使用 1.7 s 预测窗口。控制器切换会交接零速，余速、点云或时效检查仍能拦停。
- **短退试验。** 仅在单人仿真箱体场景、人工模式及 `external_limited` 同时满足时启用。前进受阻、左右转动均不足且来路可核验时，尝试 −0.14 m/s 的短退。达到 7.5 cm、1.60 s、转动空间恢复或条件失效时结束请求。车体实际位移含停车余动。庭院与实机未启用，后方没有实时深度观测。

[引导与恢复](ros2/rk_cameraman_nav2/rk_cameraman_nav2/local_path_guide.py) · [短退触发条件](ros2/rk_cameraman_nav2/rk_cameraman_nav2/short_retreat.py)

#### 7. 二维跟随、云台与跟随距离

- 保留二维框面积开方作为尺度输入，结合相机光轴和云台实测角计算底盘视线。新增框尺度变化率和水平视线变化率补偿，人物横移或越过中线时更早修正底盘朝向，快速靠近时逐步收回追赶速度。底盘最终速度由导航输出。
- 内置跟随针对已稳定确认、同 ID 且直行通畅的目标增加单帧漏检接续。继续沿用上一条有效参考的原始时戳。持续失锁、身份不确定或地图过期会撤销参考，不能无限续期。
- 新增 `GimbalServo.tracking()` 跟踪配置，水平、垂直比例增益为 6 和 3，滤波时间常数 65 ms，水平提前量系数 0.72。本地外部跟随应用调用该配置。包内 `gimbal_tracking_node.py` 仍显式构造常规伺服器，升级不会自动切换所有视觉入口。
- 仿真运动层的云台目标软限位从偏航 ±0.35 rad、俯仰 ±0.12 rad 调至 ±75°、±15°，目标变化率上限从 0.35、0.14 rad/s 调至 3.0、1.0 rad/s。机械关节范围和惯量未改。上层伺服仍可设更小的范围。
- 新增可选人物面板参数 `--follow-distance-control`，通过 `/follow_application` 参数服务调节 `follow_distance_m`。名义目标尺度为 `1.407 / 期望距离（m）`，距离必须大于 1.407 m。该换算基于仿真人物正面静立标定。转身、遮挡和运动时的真实距离会有偏差，跟随意图不读取人物米制位置或深度。

[跟随意图](ros2/rk_cameraman_visual_follow/rk_cameraman_visual_follow/follow_intent.py) · [云台伺服](ros2/rk_cameraman_visual_follow/rk_cameraman_visual_follow/servo.py) · [距离换算](ros2/rk_cameraman_visual_follow/rk_cameraman_visual_follow/follow_distance.py) · [云台边界](src/rk_cameraman_sim/control/gimbal_limits.py)

#### 8. V3 底盘制动与接管保护

- 高速快速停车在满足状态准入且速度达到 2.5 m/s 时尝试分段建立制动姿态，校核俯仰角速度上限 1.45 rad/s 和可用轮矩。校核不通过时保留受约束的回退逻辑。
- 处理高速停车刚释放又收到停车请求的情况，允许重新接管回正过程。已有支撑、无抓地受限、向前实速至少 2.2 m/s 且仍有正加速度参考等条件同时满足时，快速停车准备阶段将前馈滤波时间常数从 0.12 s 缩短到 0.06 s，降低旧前倾参考的残留。
- 保留统一的 `v, ω` 接口。规划零速、目标到达、速度配对等待、对正切换以及紧急停障具有不同原因码。普通跟踪无须挑选制动档。安全停车必须由同一裁决来源解除。
- 恢复时清空旧导航请求。恢复交接时刻及以前的指令即使延迟到达也会被拒绝，避免站稳后突然继续执行先前运动。
- 继续使用 IMU 与编码器估计、LQR、VMC、Yaw 和原有力矩分配。控制 120 Hz、物理 960 Hz，未修改 LQR 增益和 VMC 支撑参数。

[制动管理](src/rk_cameraman_sim/control/braking.py) · [运动控制](src/rk_cameraman_sim/control/motion.py) · [导航停车语义](ros2/rk_cameraman_nav2/rk_cameraman_nav2/motion_command.py) · [桥接收指令](ros2/rk_cameraman_sim_bridge/rk_cameraman_sim_bridge/motion_command.py)

#### 9. 相机标定、可视化和日志

- 机身固定深度使用实机 1280×1080 左目校正矩阵 P1，按像素中心约定缩放到 160×120。`fx/fy/cx/cy` 约为 `66.9446 / 59.5063 / 80.5709 / 57.6159 px`。深度投影与 `CameraInfo` 共用内参，采样 10 Hz。仿真内参对齐不包含实机的噪声、同步和深度空洞验收。
- 云台提供 320×240、15 Hz RGB。固定相机独立承担前向深度感知。云台转动不改变机身深度相机朝向。
- [三视图窗口](ros2/rk_cameraman_sim_bridge/README.md#三视图窗口)使用独立绘图线程。绘制繁忙时跳过显示帧，不积压快照。默认无需 RViz，已有无窗口启动方式保持不变。
- MuJoCo 和代价地图叠加显示上游参考 `/avoidance/reference_path`、局部引导 `/avoidance/guided_path` 和 DWB 当前局部轨迹 `/local_plan`。轨迹显示不代表已获最终放行。
- 验收录包增加原地、窄道监控结果、窄道停车区和 `/simulation/recovery_state`。排查停车时可依次核对原始候选、选用的监控结果、`/avoidance/motion_command` 原因码和 `/odom`。

[深度投影](ros2/rk_cameraman_sim_bridge/rk_cameraman_sim_bridge/depth_projection.py) · [轨迹叠加](ros2/rk_cameraman_sim_bridge/rk_cameraman_sim_bridge/trajectory_overlay.py) · [录包话题](ros2/rk_cameraman_visual_follow/launch/record_acceptance.launch.py)

### 三、从远端 main 升级时额外需要注意

以 `main` 的 `936e57f` 为比较基线。当时只有 `rk_cameraman_nav2` 一个 ROS 2 包，视觉分支已陆续完成以下变化。

| 变化 | 对接方需要做什么 |
| --- | --- |
| ROS 2 拆包 | 仿真入口移至 `rk_cameraman_sim_bridge`。导航、底盘消息、视觉跟随、仿真桥和本次新增的 DWB 插件共五个包，使用同一个工作区 |
| V3 运动指令 | 通过 [MotionCommand](ros2/rk_cameraman_interfaces/msg/MotionCommand.msg) 同拍传递线速度、偏航速度、时间、序号、来源、有效性、停车等级及原因。导航模式以 `/avoidance/motion_command` 驱动仿真桥 |
| HIL 协议 | 协议版本从 2 升至 3，板端和工作站需使用匹配版本。本次没有新增板端性能结论 |
| SDK 文档 | 新增 [V3 运动参考](docs/motion-reference.md) 和 [实测能力模型](docs/motion-response-model.json)。模型对应文档所述历史基线，不能代替本次高速制动或所有组合动作的重新标定 |
| 视觉入口 | 内置 ROS 2 示例使用 YOLOv6n 与 SparseTrack。外部跟拍应用可独立发布路径和速度上限。模型文件需单独准备 |

### 四、联调与升级检查

在现有 Ubuntu 22.04 和 ROS 2 Humble 环境中重新构建工作区。新增 C++ 插件和 ROS 消息，只更新 Python 文件会漏装插件。依赖和首次安装见 [SDK 说明](docs/sdk.md)。

```bash
./scripts/setup.sh
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source install/local_setup.bash
ros2 pkg prefix rk_cameraman_dwb_critics
ros2 interface show rk_cameraman_dwb_critics/msg/VisualBearing
python3 maps/mujoco/courtyard/build.py /tmp/v20-courtyard.xml
v20-sim --world /tmp/v20-courtyard.xml --headless --seconds 2
```

| 使用方式 | 配置和边界 |
| --- | --- |
| 只看场景、操作人物 | 按[庭院说明](maps/mujoco/courtyard/README.md)启动世界和人物遥控。未连接上游参考时，底盘保持等待 |
| 内置二维跟随 | 按[视觉说明](ros2/rk_cameraman_visual_follow/README.md)准备模型。自动入口默认视觉 / 导航为 0.60 / 0.65 m/s，人工遥控默认 1.45 / 1.45 m/s。视觉意图允许至 3.5 m/s，导航入口允许至 3.0 m/s |
| 外部应用联调 | 用 `reference:=external_limited`。上游按相同的 `odom` 时间戳发送 `Path` 和正的绝对 `SpeedLimit`。撤销时发空路径。可选视觉视线消息单独发布。入口接受 0.2–3.6 m/s 的上限配置，不代表全程可达到该速度 |
| 本地庭院复验 | 使用另行部署的 YOLO / STARK 应用、二维图像模式及 3.0 m/s、1.2 rad/s 导航上限。该组合不能仅凭仓库启动命令复制 |

### 五、已有验证与已知限制

| 范围 | 结果 | 适用边界 |
| --- | --- | --- |
| 独立导出目录 | 5 个 ROS 2 包串行构建成功，232 项 Python 测试及 1 组 C++ 制动插件测试通过 | 复用本机已有依赖。未在全新操作系统部署 |
| 庭院 | SDK 无界面站立、ROS 2 导航启动、人物遥控窗口和事件标记均已检查 | 图形入口自动检查使用隔离虚拟显示器 |
| 三视图 | 在庭院和单箱场景验证画面、窗口缩放、视角操作和退出，接入外部跟拍应用检查轨迹显示 | 工作站虚拟显示器，未在板端测量绘制开销 |
| 窄道闭环复跑 | 营地树缝、庭院花池、1.10 m 门各通过一次，分别在 8.29、9.51、8.79 s 穿越断面。通道峰值指令均为 0.80 m/s | 使用本机外部应用。10 Hz 仿真日志共 455 个样本，均未记录接触。不能据此承诺最小通行宽度 |
| 平衡接管 | 原事件复现，恢复期间保持相机发布，重新获取目标并收到前进请求 | 一次轻微失衡、人物近乎静止的对照。恢复后的短暂停车仍存在 |

**未解决或不在本次范围内**

- 导致该次倾角超过 20° 的各项因素仍待分离。保持云台视角不会消除失衡，也不能保证目标高速横移后仍在画面内。
- 历史 0.95 m 门试验中机器人未通过。狭窄空间、动态人物折返和多障碍追赶仍可能出现减速或停车。近处人物参与碰撞感知，名义跟随距离没有硬性跟踪保证。
- 同侧偏好和局部已知通道不能保证穿越任意死角。未增加全局地图、后向感知或长时遮挡身份重识别。
- 保留本机实验记录用于复盘。仓库只包含运行代码、必要资源、使用说明和包内回归用例。
