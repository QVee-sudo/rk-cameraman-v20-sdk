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

本次不覆盖原营地路线、地图4×4m、2.5m导航深度范围或默认停止区域，不导入实验高速长片与模型预算。长片/高速运行需另行明确配置、预算及现场验收。

检查：`python -B tests/runtime-input/depth_delivery_test.py`。接口迁移的本地检查不替代Linux ROS/模型端完整复验。
