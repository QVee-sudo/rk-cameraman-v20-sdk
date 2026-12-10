# 仿真深度与导航输入

共同入口可显式指定配置和导航相机，原命令无需新增必填环境变量：

```bash
python -B examples/unified_follow/run.py --sdk "$PWD" --out /new/run --scheme native_depth \
  --config config/follow_runtime/ros_time.yaml \
  --navigation-camera config/navigation_camera/sim_near_field.json
```

不指定相机文件时保留原安装和160×120导航深度尺寸。相机文件的 `positionBaseM` 是相对机身base坐标系的偏移，不是离地高度；`downPitchDeg`、`verticalFovDeg`分别为下俯角与垂直视场角。示例仅供仿真，不能代替实物标定。渲染相机、投影和TF共同读取同一份配置，配置在导入时固定，需要重启生效。

可选进程环境 `CAMERAMAN_NAV_WIDTH/HEIGHT`、`CAMERAMAN_GIMBAL_WIDTH/HEIGHT`调整尺寸，默认不变；当前跟随核心的相机能力声明仍采用4:3比例，使用其他比例前应共同校验。不要在同一进程导入投影模块后再切换安装配置。

MuJoCo3.3.7深度缓冲的无回波/非法值在共同CaptureSample交付时转换为NaN，保留原始落盘数组。32FC1消息格式不变，但订阅者须把NaN当未知，不能当自由空间。`depth_delivery.py`是仿真渲染编码适配，不应用于实物深度驱动。

正式低速配置仍为0.2m/s。若仿真配置显式声明 `simulation_speed_limit_m_s`，须为ROS Time模式，且不超过2.3m/s；`max_speed_m_s`不得超过该声明。它是运行输入边界，不是底盘或完整跟随通过证明。原加速度、力矩和轮速保护不变。该能力会传给原目标生成器与SDK；共用算法源码不修改。

原低速profile仍使用地图4×4m、2.5m导航深度范围与原停止区域。可选`ros_time_follow_2m.yaml`显式声明仿真速度能力，并配对`navigation_depth_range_m: 10.0`与`navigation_costmap_size_m: 24`。实际渲染范围、障碍标记/清除和地图范围一起接线；前视路径长度覆盖原DWB时间窗，停止区域按已有速度包络扩大，不能通过缩小保护或把未知填自由来放行。

2m/s档profile的命令上限为2.3m/s，仍不证明实际能达到该速度或可以安全停车。其显式`simulation_run_limit_s`为24秒、14秒请求停止，保留10秒物理减速观察；原profile默认20秒上限不变，显式扩展不得超过原规划桥30秒边界。这里没有提高减速度或缩短停稳门。

它不改变默认人物轨迹，持续高速跟随需要显式公开测试轨迹及服务器验收。原评分权重、控制增益、1.7秒轨迹时间窗、原轮速/力矩保护和算法不变；地图与前视配置本身属于需要共同审查的工程参数。

检查：`python -B tests/runtime-input/depth_delivery_test.py`。接口迁移的本地检查不替代Linux ROS/模型端完整复验。
