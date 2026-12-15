# 罗马庭院

场景可行区域在四周台阶以内。外墙内侧为 22 m × 16 m。机器人从 (−8, 0) 朝 +X 出发，人物从 (−4.30, 0) 出发。沿 +X 可以经过两座花池之间 1.20 m 宽的开口。十座花池、四周台阶和墙面均有碰撞体。花池底座、池壁、边沿和绿植各自用同一个几何体提供可见表面、深度和碰撞。

在仓库根目录生成 XML。生成过程只用 Python 标准库，输出引用本地资产的绝对路径。移动仓库后重新生成即可。

```bash
python3 maps/mujoco/courtyard/build.py /tmp/v20-courtyard.xml
v20-sim --world /tmp/v20-courtyard.xml
```

## 接入 ROS 2

加载工程的 ROS 2 工作区后，在第一个终端启动庭院和导航。`viewer:=true` 同屏显示三维场景、云台画面和局部代价地图，无需另开 RViz。[窗口操作与图例](../../../ros2/rk_cameraman_sim_bridge/README.md#三视图窗口)

此处使用 `follow-room` 保留自定义场地。仿真桥接会添加机身固定深度相机，单独打开 XML 时只有云台 RGB 镜头。

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_sim_bridge simulation_launch.py scene:=follow-room world:=/tmp/v20-courtyard.xml manual_person:=true reference:=external_limited max_speed:=3.0 max_yaw:=1.2 viewer:=true
```

在加载了相同工作区的第二个终端启动人物遥控。用 W 向前走，A 和 D 横移。

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 run rk_cameraman_visual_follow person_teleop --speed 1.0
```

这两个入口只提供场景、人物和导航。机器人会等待上层在 `/avoidance/reference_path` 与 `/avoidance/reference_speed_limit` 发布相同时间戳的路径和速度上限。外部视觉模型及其跟随节点需另行启动。详见[导航接口](../../../ros2/rk_cameraman_nav2/README.md)。

## 来源及改动

- 建筑和地面改编自 David Fletcher（artfletch）的 [Capitoline Museum Courtyard](https://superspl.at/scene/5ab604fa)，采用 [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/)。再分发时请保留原作者、来源、许可和改动说明。
- 从原始 3D Gaussian Splatting 场景的 SOG 数据解码位置、椭球、不透明度和零阶颜色，沿地面与四面立面正交投影并做透明度合成。补齐稀疏区域后裁切、重采样和量化，得到 `paving.png` 和四张以方位命名的贴图。运行时使用 MuJoCo 纹理绘制，无需加载高斯点云。
- 地面和立面采用简化平面，未保留视角相关反光和建筑凹凸细节。墙上拱廊属于背景，不可通行。场景尺度及花池布局为仿真测试设计，不能用于建筑尺寸测量。花池石材和植物纹理由程序生成，室内模型、精确的实景碰撞网格及实景行人均未引入。
