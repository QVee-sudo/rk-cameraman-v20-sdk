# 罗马庭院

场景可行区域在四周台阶以内。外墙内侧为 22 m × 16 m。机器人从 (−8, 0) 朝 +X 出发，人物从 (−4.30, 0) 出发。沿 +X 可以经过两座花池之间 1.20 m 宽的开口。十座花池、四周台阶和墙面均有碰撞体。花池底座、池壁、边沿和绿植各自用同一个几何体提供可见表面、深度和碰撞。

在仓库根目录生成 XML。生成过程只用 Python 标准库，输出引用本地资产的绝对路径。移动仓库后重新生成即可。

```bash
python3 maps/mujoco/courtyard/build.py /tmp/v20-courtyard.xml
v20-sim --world /tmp/v20-courtyard.xml
```

## 接入 ROS 2

加载[工作站环境](../../../docs/sdk.md#安装与运行)并[配置模型](../../../models/README.md)后，运行完整跟拍。启动器会生成庭院 XML，无需手动运行 `build.py`。仿真桥会添加机身固定深度相机。

```bash
ros2 launch rk_cameraman_bringup bringup.launch.py world:=courtyard
```

点击人物遥控窗口后，用 W 向前走，A 和 D 横移。三维场景、云台 RGB 和局部代价地图同窗显示。[窗口操作与图例](../../../ros2/rk_cameraman_sim_bridge/README.md#三视图窗口)

## 接入外部跟拍轨迹

如需替换整套上游算法，先退出完整跟拍。第一个终端启动仿真和局部导航，第二个终端启动人物遥控。两个终端及外部跟拍算法需要使用同一 ROS 域并加载相同的工作区。

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 launch rk_cameraman_bringup simulation.launch.py scene:=follow-room world:=courtyard manual_person:=true reference:=external_limited max_speed:=3.0 max_yaw:=1.2 viewer:=true
```

```bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1
ros2 run rk_cameraman_sim_bridge person_teleop --speed 1.0
```

机器人会等待外部跟拍算法在 `/navigation/reference_path` 与 `/navigation/reference_speed_limit` 发布同一时间戳的路径与速度上限。详见[导航接口](../../../ros2/rk_cameraman_nav2/README.md#轨迹契约)。

## 来源及改动

- 建筑和地面改编自 David Fletcher（artfletch）的 [Capitoline Museum Courtyard](https://superspl.at/scene/5ab604fa)，采用 [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/)。再分发时请保留原作者、来源、许可和改动说明。
- 从原始 3D Gaussian Splatting 场景的 SOG 数据解码位置、椭球、不透明度和零阶颜色，沿地面与四面立面正交投影并做透明度合成。补齐稀疏区域后裁切、重采样和量化，得到 `paving.png` 和四张以方位命名的贴图。运行时使用 MuJoCo 纹理绘制，无需加载高斯点云。
- 地面和立面采用简化平面，未保留视角相关反光和建筑凹凸细节。墙上拱廊属于背景，不可通行。场景尺度及花池布局为仿真测试设计，不能用于建筑尺寸测量。花池石材和植物纹理由程序生成，室内模型、精确的实景碰撞网格及实景行人均未引入。
