# 参考目标交接

`reference_handoff: true`仅在ROS Time配置启用；未指定时保留原参考管理与导航更新方式。示例 `config/follow_runtime/ros_time_follow.yaml`沿用0.2m/s默认速度，不包含模型预热。

收到新目标仅表示候选已登记。旧目标在自己的原始期限内仍可执行；实际导航动作反馈与后续速度候选匹配到新目标后，才提交切换。旧目标到期而新目标未接管时输出零速。STOP、撤销、上下文变更和时间回退不得等待目标接管。

`/follow/navigation_binding`、`/follow/guard_diagnostic`使用DiagnosticArray记录目标ID、源时间、候选/许可序号和交接状态。现有类型化消息不变，但新配置的发布端/接收端必须一起部署，共同配置哈希仍需一致。

Nav2原始和过滤后的Twist没有路径ID。本适配按实际动作反馈与速度接收顺序作外部关联，不证明Nav2内部原子路径来源；遇到未确认顺序等待，安全零速/无效状态即时撤回。

原生深度方案传递原算法已有的控制点和最多0.5秒预测点，转换为有限ROS路径；不新增预测算法，不延长父目标期限。非法/过长路径仍拒绝。

检查：`python -B tests/runtime-input/reference_handoff_test.py`。完整组合的Linux ROS现场验证需另行进行，本地规则检查不授稳定跟随或实机资格。
