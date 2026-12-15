# 跟拍模型

首帧用 YOLOv8n 选择置信度最高的唯一行人，随后用 STARK-ST50 连续跟踪。服务只接收云台 RGB 图像及帧标识。模型依赖在单独的 Python 环境中运行，SDK 无需安装 PyTorch。

## 接入团队已有模型包

向算法组取得湖滨版模型资产和匹配的推理环境。设置配置文件路径后，在同一终端运行跟拍启动命令。

```bash
export RK_CAMERAMAN_MODEL_RUNTIME="$HOME/models/cameraman/model-runtime.json"
```

也可将配置文件放到默认位置 `~/.config/rk_cameraman/model-runtime.json`。路径相对配置文件解析。已有配置的 `originalFullEnvironment.PYTHONPATH` 和 `cudaVisibleDevices` 仍可使用。首次部署可复制 [配置示例](model-runtime.example.json)，逐项填写本机路径。

| 配置 | 用途 |
|---|---|
| python | 独立推理环境的 Python 可执行文件 |
| pythonpath | 额外依赖目录，依赖均已安装时可省略 |
| frozenDir | 冻结的模型封装、推理配置与 SHA-256 校验清单 |
| starkSource | 与清单一致的 STARK 源码目录，含 lib 和 experiments |
| yoloWeights、starkWeights | 两个权重文件 |
| cudaVisibleDevices | 可选，未设置时沿用环境中可见的第一张 CUDA 设备 |

本机验证组合为 Python 3.12、torch 2.7.1+cu118、torchvision 0.22.1+cu118、ultralytics 8.3.203、NumPy 2.2.5、OpenCV 4.13.0、PyYAML 6.0.3 和 easydict 1.15。其他组合尚未验证。启动时校验模型封装、配置、权重和 STARK 源码，禁止自动下载。权重及第三方代码随团队模型包单独管理。

## 核对冻结版本

若模型包缺失 frozen 目录，可在包含上游提交 `9a68a6d` 的仓库中执行以下命令，导出到新的空目录并更新配置中的 frozenDir。

```bash
mkdir -p "$HOME/models/cameraman/payload"
git archive 9a68a6d src/adapters/vision/camp-ros/frozen \
  | tar -x -C "$HOME/models/cameraman/payload"
```

| 文件 | SHA-256 |
|---|---|
| yolov8n.pt | `f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36` |
| STARKST_ep0050.pth.tar | `23c8a677d9c2163e96e5225c1648ac4803e43232aef7c79044a367bde4a86b95` |

模型加载成功后创建 Unix 域套接字，路径由启动器通过 `CAMERAMAN_MODEL_SOCKET` 传递。模型输出目录中的 `MODEL-LOAD.json` 记录实际设备、权重及配置摘要，`frames.jsonl` 可按 runId 和 frameIndex 与视觉结果对齐。
