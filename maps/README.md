# V20 测试场景

场景采用统一名称。`isaac/` 保留同事提供的 OpenUSD 场景、人物动画、材质和相机入口。`mujoco/` 通过相对引用使用 SDK 的 V20 模型，并复用适用地图的静态障碍几何。

| 场景 | Isaac Sim | MuJoCo |
| --- | --- | --- |
| L1 空旷运动场 | [l1.usda](isaac/l1.usda) | [l1.xml](mujoco/l1.xml)，平地物理测试 |
| L2 路径障碍 | [l2-path.usda](isaac/l2-path.usda) | [l2-path.xml](mujoco/l2-path.xml)，路径挡块及立柱 |
| L2 视线遮挡 | [l2-sight.usda](isaac/l2-sight.usda) | [l2-sight.xml](mujoco/l2-sight.xml)，遮挡板及立柱 |
| L3 多人物 | [l3.usda](isaac/l3.usda) | [l3.xml](mujoco/l3.xml)，静态运动场 |
| Camp-V2 营地 | [camp-v2.usda](isaac/camp-v2.usda) | 原场景无物理碰撞定义，当前用于 Isaac 视觉场景 |
| 罗马庭院 | 无 | [生成庭院 MJCF](mujoco/courtyard/README.md)，实拍高斯场景烘焙、花池和 1.20 m 通道 |

## 打开场景

Isaac Sim 可直接打开表里的 `.usda`。机器人资产位于 [`assets/robot/usd/`](../src/rk_cameraman_sim/assets/robot/usd/)，按需加入场景。

MuJoCo 在仓库根目录通过 SDK 启动，例如加载 L2 路径障碍场。

```bash
v20-sim --world maps/mujoco/l2-path.xml
```

ROS 2 工作区已构建和加载时，可用同一张地图启动。`scene:=flat` 使用地图自带的布置，避免叠加联调入口的默认箱体。

```bash
ros2 launch rk_cameraman_nav2 simulation_launch.py scene:=flat world:=maps/mujoco/l2-path.xml
```

F2 人物验收使用 `visual_follow.launch.py scene:=follow-sight`。该入口复用 L2 的遮挡板和立柱，与跟拍用的 V20、双相机和 Rocketbox 人物组装。场景组整体绕竖直轴转 90°，再平移至机器人前方侧边，起步中线保持可通行。遮挡板和立柱继续参与深度渲染和碰撞检查。 [人物遥控验收](../ros2/rk_cameraman_visual_follow/README.md#人物遥控验收)

## 对齐范围

- OpenUSD 使用米制、Z 轴向上。MuJoCo 适配保留障碍中心和尺寸，沿用 V20 现有赛道地面与接触参数。USD 地面为 200 × 200 m，MJCF 地面为 120 × 120 m。
- MuJoCo 版本覆盖静态几何，不包含 USD 的人物动画、纹理和相机轨迹。L3 的多人物测试使用 Isaac 原生入口。Camp-V2 的碰撞体需补齐后再开展物理测试。
- 在工作站验证了五个 USD 入口能组成完整场景并解析资源路径。Isaac Sim 图形和 PhysX 运行待验证。

## 资产来源

罗马庭院使用 David Fletcher 的 [Capitoline Museum Courtyard](https://superspl.at/scene/5ab604fa)，按 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) 许可烘焙并重新布置场景。

其余场景来自 `isaac-L1`、`isaac-L2-path`、`isaac-L2-sight`、`isaac-L3` 与 `isaac-Camp-V2` 的 1.0.0 资产包。L1–L3 的公共依赖只保留一份。两个人物行走层由文本 USDA 转为二进制 USDC，并核对了写入前后的 USD 属性与时间采样。作者提供的 GLB 源文件位于 `isaac/sources/`。

L1–L3 保留 CesiumMan 的 CC BY 4.0 署名、修改记录和 Cesium 标识说明，以及 Poly Haven 地面材质的 CC0 说明。Camp-V2 保留人物、家具与植被的 CC0 许可和来源。 [基础场景许可](isaac/licenses/basic/) · [营地场景许可](isaac/licenses/camp-v2/)
