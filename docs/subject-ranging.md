# 三种主体测距，共同目标生成

`scheme` 沿用原有的 `rgb_2d` 画面伺服和 `native_depth` 三维目标生成。只有三维入口可通过 `ranging_backend` 改选距离来源。原配置省略该字段时沿用原生深度，二维入口仍不读取主体深度。

| 后端 | 输入及含义 |
|---|---|
| `native_depth` | 当前公开人物框中心20%ROI的原生轴Z中位数，至少一半像素有限且为正；沿原有计算，不修改raw深度 |
| `height_prior` | 同一人物框、实际相机K和公开身高先验，`Z=fy*H/h`；默认H=1.7m，依赖完整直立人体假设，姿态、截断和个体身高会带来误差 |
| `learned_depth` | 官方DepthAnythingV2 Metric VKITTI Small从当前RGB预测原尺寸深度图，再取同样ROI；没有尺度对齐、校准、训练或原生深度回退 |

共同输出保留采集时间、人物选择、有效性、轴Z/视线距离、来源和诊断。身高及模型测距以`external-result`进入已有下游测量接口；assembly新增`enableExternalMeasurement`显式准入，缺省关闭，与`enableSimMeasurement`分开。不将估计距离伪标成`sim-sensor`。它们的精度未标定，`rangeStdDevM=null`；原生后端沿用旧DTO，不能把它的0值解释成实机零误差。

三者共用检测/跟踪、状态估计/预测、目标生成、Nav2、许可及SDK门。非原生后端不读取`CaptureSample.depth.data`，无效也不回退。**导航避障仍统一使用原生深度**，因此这不是整车纯RGB导航。

当前有限仿真中，原生/身高后端完成跟随；学习后端已被共同核心消费，但距离偏大触发原有`PATH_BOUND`保护而提前停止，**不是已通过跟随的默认替代品**。没有为让它通过而缩放距离或放宽路径保护。既有官方入口对首个源帧的完整FP32深度图复算与新接入结果逐字节一致，只授该单图接线资格，不证明所有场景精度。

## 配置和启动

先按[部署说明](deployment.md)准备 Linux ROS/MuJoCo、消息包和独立模型环境。两个 Bash 终端均在仓库根目录，设置相同的 `REPO`、`WORK`、`RUN`、`RUNTIME`、`CAMERAMAN_MODEL_SOCKET` 和独立 ROS 域，创建 `$WORK/runs` 与 `$WORK/models`。用下述命令替换部署说明中的两条启动命令。

三种配置都须显式传入 `--runtime`。按[示例](../examples/camp_ros/model-runtime.example.json)填写本机模型 Python、环境、可见 GPU、STARK 源码及 YOLO/STARK 权重的实际路径。仓库不附带 `vision/MODEL-RUNTIME.json` 或权重。模型环境须匹配[固定配置](../src/adapters/vision/camp-ros/frozen/config.json)中的 Ultralytics 8.3.203 和[来源清单](../src/adapters/vision/camp-ros/frozen/MODEL-READY.json)。

两个终端均执行 `BACKEND=height_prior`，也可改为 `native_depth` 或 `learned_depth`。对应配置文件为

- `config/follow_runtime/ranging_native_depth.yaml`
- `config/follow_runtime/ranging_height_prior.yaml`
- `config/follow_runtime/ranging_learned_depth.yaml`

三份示例除后端和profile标识外参数相同，显式仿真命令上限1m/s、12秒停止、20秒结束；不改变原来的低速和2m/s配置。也不是实机能力声明。

如需两路相机均以 640×480 运行，启动应用前设置 `export CAMERAMAN_GIMBAL_WIDTH=640 CAMERAMAN_GIMBAL_HEIGHT=480 CAMERAMAN_NAV_WIDTH=640 CAMERAMAN_NAV_HEIGHT=480`。配置文件本身不指定分辨率，也不改变默认场景路线。

终端 A 启动中继。仅实验性学习后端需预先设置 `METRIC_SOURCE`、`METRIC_WEIGHTS` 两个绝对路径。

```bash
extra=()
if [[ "$BACKEND" == learned_depth ]]; then
  extra=(--metric-source "${METRIC_SOURCE:?}" --metric-weights "${METRIC_WEIGHTS:?}")
fi
python -B src/adapters/mujoco/camp/model_relay.py \
  --payload "$REPO" --work "$WORK" --out "$WORK/models/$RUN" \
  --runtime "$RUNTIME" --ranging-backend "$BACKEND" "${extra[@]}"
```

确认中继仍在运行且已生成 `MODEL-LOADED.json` 和 socket 后，在终端 B 启动共同入口。中继后端须与配置一致。旧中继未标明后端时只可按原生处理。

```bash
python -B examples/unified_follow/run.py --sdk "$REPO" \
  --out "$WORK/runs/$RUN" --scheme native_depth \
  --config "$REPO/config/follow_runtime/ranging_${BACKEND}.yaml"
```

## 关闭与切换

应用结束或启动失败后，若中继仍在监听且部署管理器没有代发关闭请求，在终端 B 发送一次关闭请求。

```bash
PYTHONPATH="$REPO/src/adapters/ros2/unified_follow" python -B -c \
  'import os, inference_startup as rpc; print(rpc.model_rpc(os.environ["CAMERAMAN_MODEL_SOCKET"], {"op":"close"}, timeout=35))'
```

等待终端 A 实际退出，检查退出码及 `$WORK/models/$RUN/RELAY-CLOSE.json` 的 `exitCode=0`、`normalClose=true` 和 `providerGone=true`，同时核对应用 `RESULT.json` 与全部自有子进程。仅收到应答不足以确认退出。超时由部署层有界回收并记录失败。切换后端要使用新目录、新会话和新模型进程，不支持热切换。

## 学习后端与输出

学习后端另需部署者提供以下只读材料，服务不自动下载或校准。

- `--metric-source` 指向包含 `OFFICIAL-SOURCE.json` 和 `official/metric_depth/depth_anything_v2/` 的包根。官方代码修订为 `a561b849ebae10a6f5ef49e26c83cbbcd36c71bf`。清单 SHA256 须为 `2ea677f8d775fdfa4f5aeeed562a754a19057b208cafc38cb6c918d2bc622f4c`，包内所有清单路径和文件内容均须匹配。
- `--metric-weights` 指向 VKITTI Small 权重文件，大小 99221808 字节，SHA256 为 `9203e538d35255c90dda4b7fedb47ff33fe725497bcca3b1e53b3a65ee63f0cb`。

只在学习后端加载第三个模型。沿用 FP32、vits、features 64、输出通道 48/96/192/384、max_depth 80、短边 518 及原始预处理与插值规则，原 YOLO/STARK 权重和算法不变。

`RANGING.jsonl`保存应用实际消费的来源、RGB SHA、框、K、采集时间、距离、有效性；学习侧`metric-depth/MAPS.jsonl`与FP32原图绑定。不能把不同闭环轨迹导致的不同图像称为同图配对。原生ROI表面仅作传感参考，不等同人体中心物理真值。

启动就绪、ROS Time、来源期限、目标交接和最终许可门继续有效；锁步等待模型时不推进物理，不是实时性能证明。模型退出偶发超时和物理停车限制继续按工程TODO记录，本模块不把异常退出改成通过。

当前启动预热报告仍只覆盖原YOLO/STARK的8次前向；学习深度加载在模型服务就绪前完成，但没有把学习深度首个前向另作预热门，其正式调用耗时单独记录。不能拿原`INFERENCE_READY`报告证明学习模型或全链满足端到端2秒/实时预算。学习后端当前只按已验CUDA0环境提供，不声明CPU/NPU部署资格。

检查：`tests/runtime-input/subject_ranging_test.py`验证后端隔离/源绑定/原生等值/缺测；`node --test tests/runtime-input/external_measurement_test.mjs`验证新来源须显式准入。Windows纯ROI检查从原geometry源码取实际函数以隔离未安装的SciPy位姿依赖；完整模块导入和ROS/GPU另在Linux核验。
