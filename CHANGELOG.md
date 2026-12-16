# RK-Cameraman V20 更新日志

## 2026-12-16 · 跟拍与导航独立运行

1. 跟拍包接管模型启动、跟距换算和参考交接。完整跟拍仍用原来的一键启动命令。
2. 导航与仿真可单独构建。替换跟拍算法时，保持参考路径和速度上限接口一致即可。
3. 遥控窗口通过可选服务 `/follow/distance` 调距。上层未提供服务时，调距按钮不可用，人物仍可遥控。

更新后在新终端执行 `./scripts/setup.sh` 并[加载环境](README.md#启动跟拍)。本次保留原跟拍、DWB 和底盘控制参数。

## 2026-12-15 · 湖滨跟拍与导航拆分

1. 默认启动湖滨公园，支持人物遥控、三视图、跟距调节和可选录包。
2. 统一由 `rk_cameraman_bringup` 启动跟拍、导航与仿真。内置跟拍采用 YOLOv8n 和 STARK-ST50。
3. 外部跟拍算法可直接发送参考路径和速度上限。导航接入话题改用 `/navigation/`，底盘执行 `/navigation/motion_command`。
4. 新增密集障碍湖滨场景，原四张 MuJoCo 赛道移至 `maps/mujoco/test_track/`。本次沿用原有底层控制器。

**升级说明**　拉取 `feature/visual-follow-v1` 后请在新终端运行 `./scripts/setup.sh`，按[模型说明](models/README.md)配置团队模型包，再使用[新版启动命令](README.md#启动跟拍)。旧版 `rk_cameraman_visual_follow` 启动命令已移除。[外部算法接入](ros2/rk_cameraman_follow/README.md#接入外部跟拍算法)

## 2026-12-15 · 三视图与庭院场景

1. 新增[三视图界面](README.md#三视图联调)，同屏显示 3D 仿真、云台画面和局部代价地图。
2. 新增[罗马庭院](maps/mujoco/courtyard/README.md)，支持遥控人物绕过花池、穿行窄道。
3. 优化视觉跟随，人物横移时更早转向，减少单帧漏检引起的停顿。
4. 优化绕障和制动，DWB 选路时检查停车距离，确认窄道可通行后低速通过。
5. 修复轻微失衡时云台自动回中、画面中断的问题。
6. 机身固定深度相机的仿真内参已对齐实机标定值。

### 当时的启动方式

拉取 `feature/visual-follow-v1` 后，在仓库根目录执行 `./scripts/setup.sh` 重新构建。启动 ROS 2 仿真时加 `viewer:=true` 即可打开三视图，无需另开 RViz。

单独启动仿真时，底盘会等待上游轨迹。该版自动跟随需另行启动跟拍应用。
