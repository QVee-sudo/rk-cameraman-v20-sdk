# V20 测试场景

场景采用统一名称。`isaac/` 保留同事提供的 OpenUSD 场景、人物动画、材质和相机入口。`mujoco/` 通过相对引用使用 SDK 的 V20 模型，并复用适用地图的静态障碍几何。

| 场景 | Isaac Sim | MuJoCo |
| --- | --- | --- |
| L1 空旷运动场 | [l1.usda](isaac/l1.usda) | [l1.xml](mujoco/test_track/l1.xml)，平地物理测试 |
| L2 路径障碍 | [l2-path.usda](isaac/l2-path.usda) | [l2-path.xml](mujoco/test_track/l2-path.xml)，路径挡块及立柱 |
| L2 视线遮挡 | [l2-sight.usda](isaac/l2-sight.usda) | [l2-sight.xml](mujoco/test_track/l2-sight.xml)，遮挡板及立柱 |
| L3 多人物 | [l3.usda](isaac/l3.usda) | [l3.xml](mujoco/test_track/l3.xml)，静态运动场 |
| Camp-V2 营地 | [camp-v2.usda](isaac/camp-v2.usda) | 原场景无物理碰撞定义，当前用于 Isaac 视觉场景 |
| 湖滨公园 | 无 | [默认与密集障碍两种布局](mujoco/big_spring_park/README.md)，人物遥控与视觉跟拍 |
| 罗马庭院 | 无 | [生成庭院 MJCF](mujoco/courtyard/README.md)，实拍高斯场景烘焙、花池和 1.20 m 通道 |

## 打开场景

Isaac Sim 可直接打开表里的 `.usda`。机器人资产位于 [`assets/robot/usd/`](../src/rk_cameraman_sim/assets/robot/usd/)，按需加入场景。

MuJoCo 在仓库根目录通过 SDK 启动，例如加载 L2 路径障碍场。

```bash
v20-sim --world maps/mujoco/test_track/l2-path.xml
```

ROS 2 工作区已构建和加载时，可用同一张地图启动。`scene:=flat` 使用地图自带的布置，避免叠加联调入口的默认箱体。

```bash
ros2 launch rk_cameraman_bringup simulation.launch.py scene:=flat world:=maps/mujoco/test_track/l2-path.xml viewer:=true
```

上面的入口等待外部路径。只验证导航可使用[固定路径示例](../ros2/rk_cameraman_nav2/README.md#独立验证导航)。

## 完整跟拍场景

[配置模型](../models/README.md)后选择一条命令。每次启动都会打开[三视图与人物遥控窗口](../ros2/rk_cameraman_sim_bridge/README.md#三视图窗口)。

```bash
# 默认湖滨公园
ros2 launch rk_cameraman_bringup bringup.launch.py
# 湖滨公园，增加静态障碍物
ros2 launch rk_cameraman_bringup bringup.launch.py world:=big_spring_park_dense
# 罗马庭院，自动生成场景
ros2 launch rk_cameraman_bringup bringup.launch.py world:=courtyard
```

若需复查 L2 遮挡板和立柱，在 `simulation.launch.py` 使用 `scene:=follow-sight`。这个独立仿真入口将遮挡组绕竖直轴转 90° 后平移到机器人前方侧边，保留起步通道、深度渲染和碰撞检查，跟拍算法需另行接入。

## 对齐范围

- OpenUSD 使用米制、Z 轴向上。MuJoCo 适配保留障碍中心和尺寸，沿用 V20 现有赛道地面与接触参数。USD 地面为 200 × 200 m，MJCF 地面为 120 × 120 m。
- MuJoCo 版本覆盖静态几何，不包含 USD 的人物动画、纹理和相机轨迹。L3 的多人物测试使用 Isaac 原生入口。Camp-V2 的碰撞体需补齐后再开展物理测试。
- 在工作站验证了五个 USD 入口能组成完整场景并解析资源路径。Isaac Sim 图形和 PhysX 运行待验证。

## 资产来源

湖滨公园使用 [© OpenStreetMap contributors](https://www.openstreetmap.org/copyright) 的数据，详见[数据来源与 ODbL 许可](mujoco/big_spring_park/README.md)。

罗马庭院使用 David Fletcher 的 [Capitoline Museum Courtyard](https://superspl.at/scene/5ab604fa)，按 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) 许可烘焙并重新布置场景。

其余场景来自 `isaac-L1`、`isaac-L2-path`、`isaac-L2-sight`、`isaac-L3` 与 `isaac-Camp-V2` 的 1.0.0 资产包。L1–L3 的公共依赖只保留一份。两个人物行走层由文本 USDA 转为二进制 USDC，并核对了写入前后的 USD 属性与时间采样。作者提供的 GLB 源文件位于 `isaac/sources/`。

L1–L3 保留 CesiumMan 的 CC BY 4.0 署名、修改记录和 Cesium 标识说明，以及 Poly Haven 地面材质的 CC0 说明。Camp-V2 保留人物、家具与植被的 CC0 许可和来源。 [基础场景许可](isaac/licenses/basic/) · [营地场景许可](isaac/licenses/camp-v2/)
