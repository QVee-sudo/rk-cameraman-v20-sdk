# 公开RGB视觉提供器

`provider.py`在独立模型Python中运行YOLO/STARK。`frozen`包含接口、配置和来源锁，不含外部权重；模型源码、权重及许可证由部署者提供。

输入为绑定SHA、源序号和采集时间的公开RGB，输出人物框与跟踪结果。私有物理真值不能进入模型。深度由适配层在模型之后按公开框取样。

先配置既有Torch/OpenCV环境及匹配权重，不自动安装、下载或联网。SDK/ROS和模型Python/PYTHONPATH分离。通过[模型中继](../../mujoco/camp/model_relay.py)提供Unix socket，参数见[部署说明](../../../../docs/deployment.md)。

仅支持当前单人初始化/跟踪流程，不保证多人身份、遮挡恢复或硬实时。缓存和日志写新输出；顶层forward数、STARK处理帧数和加载次数是不同指标。
