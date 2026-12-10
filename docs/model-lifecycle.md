# 模型工作进程的启动与关闭

`model_relay.py`启动独立`worker.py`，后者运行原`provider.py`。模型代码、权重、参数、公开RGB协议和计数上限保持原定义；没有预热或跨任务常驻功能。

provider返回后，worker在Python和CUDA运行时仍可用时释放保留的模型调用引用、回收循环引用并同步/释放空闲CUDA缓存，避免把这些操作留到解释器全局清理阶段。relay在关闭请求应答后关闭输入管道，并等待实际子进程退出。原10秒自然退出上限及失败时的有界SIGTERM/SIGKILL回收保留，没有强制成功退出或把信号退出改成0。

三个状态分别解释：

| 记录 | 能证明什么 |
|---|---|
| provider的close应答、COUNTERS.complete | 已处理关闭请求并持久化计数，不代表进程已退出 |
| `provider/WORKER-EXIT.json` | provider函数返回及引用清理已完成；异常不会转换为成功 |
| relay退出码、`RELAY-CLOSE.json`、外层单元/PID检查 | 实际工作进程是否自然退出、是否需要信号回收、是否仍有后代存活 |

只有实际退出码0、无信号回收及全部后代关闭才算正常收尾。`normalClose=true`只表示收到了关闭请求。日志、线程诊断与性能时长不改写ROS Time、采集时间或目标期限。

本地无模型检查：`python -B tests/runtime-input/model_exit_test.py`。GPU和完整模型关闭仍须在服务器验证，不能仅凭本地替身测试判断通过。

模型通信的等待上限由只读参数 model_request_timeout_s 配置（缺省20秒，最大60秒）。2m/s ROS锁步仿真配置显式设为60秒，以容纳没有预热的首次推理；此参数只限制进程通信的真实等待，不改变 ROS Time 观测和目标有效期，也不代表选择主体后2秒可用。连接断开时保留已完成回复的来源记录，继续接收关闭请求；不会把超时转换为成功。

ROS锁步仿真的进程运行上限 simulation_runtime_limit_s 与 ROS Time 场景时长分开：默认220秒，最大480秒；2m/s示例显式设420秒，以覆盖冷调用、逐步Nav2确认及停车观察。超限仍报错并回收进程，不能延长来源/目标有效期。
