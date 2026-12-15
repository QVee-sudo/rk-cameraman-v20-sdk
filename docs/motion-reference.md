# V3 运动参考与安全接口

```mermaid
flowchart LR
    U[Nav2 · 跟拍 · 遥控] -->|目标 v、ω 与裁决| A[时效检查与安全联锁]
    A --> R[统一运动参考]
    R -->|位置、速度、平衡姿态与轮矩前馈| C[LQR · VMC · Yaw]
    C --> T[平衡优先的轮矩分配与电机保护]
    T --> V[V20]
    V --> S[IMU · 轮和髋编码器]
    S --> E[状态估计]
    E --> R
    E --> C
```

上层发布期望的线速度和偏航角速度，负责路径、局部避障和拍摄平顺性。底盘以 120 Hz 输出当前可执行的完整参考，传感器与物理按会话时钟同步。赛道的普通参考保持原有 `0.74 m/s²` 斜率和移动平均。额定平地默认中间腿姿下，非零减速及快停后接续使用上一拍已生效的俯仰、俯仰率和轮矩前馈。有限俯仰轨迹依据目标速度差、实际姿态、线角速度和剩余轮矩选择。候选超出可行范围时使用受控退出或普通参考。

## Python 调用

普通运动兼容 `MotionCommand(v, omega)`。若传输层需要鉴别时序，使用当前仿真或板端会话时钟填写 `stamp_s`。同源时间戳相同且确实有新消息时，填写递增的 `sequence`。旧包及重复包不延长有效期。`valid=False` 请求零速并保持已有安全联锁。

```python
from rk_cameraman_sim import MotionCommand, SafetyStop, Simulation

with Simulation("track") as sim:
    sim.step(MotionCommand(0.5, 0.2, stamp_s=sim.time_s, source="planner"))
    sim.step(MotionCommand(stamp_s=sim.time_s, source="safety",
                           safety_stop=SafetyStop(True, "front_obstacle")))
    sim.step(MotionCommand(0.5, 0.2, stamp_s=sim.time_s, source="planner"))
    assert sim.observation.command.speed_m_s == 0.0
    # 障碍解除后由同一个权威来源更新联锁。
    sim.step(MotionCommand(stamp_s=sim.time_s, source="safety", safety_stop=SafetyStop(False)))
    observation = sim.step(MotionCommand(0.5, 0.2, stamp_s=sim.time_s, source="planner"))
    print(observation.motion_reference)
```

`source` 用于标识受信任的调用者。每个停车来源独立持有联锁，清除需要同来源的新鲜且有效的明确解除消息。任何联锁生效时执行双零。更换普通运动来源或超时均保持联锁。`v=0、ω≠0` 保留原地转向语义。`SafetyStop(rapid=True)` 用于碰撞风险、感知或定位故障等紧急裁决。已有参考限速和路径配对联锁可用 `rapid=False`，底盘仍首拍执行零速参考，连续约 0.11 s 后才允许建立强化制动姿态。重复双零沿用当前停车过程。

`observation.motion_reference` 为这一拍在控制器内使用的 `MotionSetpoint`。纵向位置按行驶方向积分，独立于 `odom.x`，单位 m。纵向速度与加速度为 m/s、m/s²。俯仰含当前腿姿的平衡俯仰，航向沿会话估计坐标系积分，角度和角速度为 rad、rad/s。`wheel_torque_ff_nm` 为进入双轮分配之前的前馈总轮矩。初始观测和恢复期间无有效参考时为 `None`。源消息时间戳记录在 `observation.command.stamp_s`，观测时间为物理子步执行后产生的时间。

## ROS 2 与 DWB

完整跟拍中，`local_navigation` 是 `/navigation/motion_command` 的唯一发布者。`simulation` 从这一话题接收 [MotionCommand](../ros2/rk_cameraman_interfaces/msg/MotionCommand.msg)，其中包含最终速度目标、来源、裁决、发送时刻和序号。`/cmd_vel` 同步发布兼容的速度数值，供上层订阅。单独运行仿真桥时可显式选择 Twist 输入。

DWB 保持 20 Hz、纵向参数 `+0.74/−0.74 m/s²` 和 1.7 s 预测时域。加减速参数用于估计候选和前向积分。底盘实际制动会受到俯仰建立、前馈、转向和滑移影响。评估动态响应时，分别使用普通恒目标模型、连续 20 Hz 重放和独立的安全停车包络。离线标定的纵向延迟模型改善了恒指令预测，直接替换为拟合斜率会使逐拍回放误差增大。 [已测能力模型](motion-response-model.json) · [ROS 2 启动与话题](../ros2/rk_cameraman_nav2/README.md)

## 后续 RK3588 硬件在环验收

先用当前代码重新生成板端包。V3 的协议版本和源码指纹要求主机、板端来自同版。先运行 loopback 和板端 lockstep，比较安全断流、滞留旧包、重发零速、同源解除、3→1 与制动接续的参考和实际轮矩。再使用 realtime 时钟，从传感器包开始记录板端计算、往返、主机应用及整步延迟的 P95、P99 和最大值。套用已有协议的 6 ms 应答和 8.33 ms 整步时限。最后在板端同时运行计划部署的 ROS 2 与避障负载，再运行同步 20 Hz 指令回放并检查失效时零速或暂停。 [板端打包与通信](../hil/README.md)
