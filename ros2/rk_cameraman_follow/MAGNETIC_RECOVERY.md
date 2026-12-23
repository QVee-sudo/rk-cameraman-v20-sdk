# 磁航向辅助搜索

`rk_cameraman_follow.gimbal.magnetic_recovery` 是独立的 Python 3.10+ 库，只依赖标准库。它估计失去目标后的水平搜索方向。默认启动流程不会启用此库。仿真入口与选择方式见[主体找回](SUBJECT_FOLLOW.md#遮挡后的主体找回)。

## 仿真输入与验证

`recovery:=magnetic` 启用手机位移订阅。仿真入口用里程计偏航角合成车端磁场，假设车端和手机端有共同的磁北参考。两个航向只能对齐坐标轴，无法单独给出人的位置。起点来自失锁前的视觉定位。需要另行提供手机端的累计位移，未连接手机发布端时仍能运行，但只能验证视觉回退。

发布方在同一 ROS 域向 `/follow/phone_obs` 发送 `std_msgs/msg/String`，每条消息的 `data` 是一个 JSON 对象。当前订阅采用传感器 QoS。下例的采样时刻为仿真第 6 秒，收包时刻为第 6.08 秒。

```json
{"session":"00000000000000000000000000000000","seq":301,"stampNs":6000000000,"arrivalNs":6080000000,"xM":1.36,"yM":0.0,"epoch":0,"valid":true,"lateStep":null}
```

| 字段 | 发布约定 |
|---|---|
| `session` | 必须替换成当前会话目录 `context.json` 的 `session`。切换会话后丢弃旧数据。 |
| `seq`、`stampNs`、`arrivalNs` | 正整数序号、采样和抵达时刻。时间统一到 ROS 时间，单位纳秒。序号和采样戳严格递增，抵达时刻不早于采样且不可倒退。 |
| `xM`、`yM` | 同一段起点起算的累计东向、北向位移，单位米。不得直接传经纬度、手机坐标轴加速度或人体世界坐标。 |
| `epoch`、`valid` | 从 0 起的分段号和布尔有效位。断段时提交无效样本，恢复时使用新的段号，不跨段连接位移。 |
| `lateStep` | 无延迟确认时传 `null`。否则传含 `stampNs`、`eastM`、`northM` 的对象，保留较早的首步时刻和位移。首步已经包含在累计位移中，不要再加一次。 |

手机观测以图像曝光为准，超过 500 毫秒的样本不能延长为新的有效位移。查看会话 `VISION.jsonl`，`recovery.p83.usedPhone` 表示该帧的方向估计是否采用手机信息，`recovery.hintUsed` 表示模型有无使用方向。单看模式名、收到包数或云台转向都无法证明磁辅助生效。车端来源 `ideal_odom` 表示合成数据。当前接口不直接接收 Android 原始传感器读数。

## 准备输入

每个目标和会话各用一套实例。将两端采样、实际收包和图像曝光时刻转换到同一时基，使用非负整数纳秒。每条输入流的采样时间须严格递增，收包时间须单调不减且不早于采样时间。

传感器三轴量在同一设备坐标系下同步采样。调用前校正安装朝向和磁场软硬铁误差。`up` 指向上方，磁场用 µT，右手角速度用 rad/s，去重力线加速度用 m/s²。校准无效时传入 `calibrated=False`。

- 手机的正 X 向右，正 Y 指向顶部，正 Z 垂直屏幕向外。`MagneticPDR.update` 假设手机顶部朝向步行方向，每步按 0.68 米计算。输出包括每段累计的 `eastM`、`northM`、分段号 `epoch`、有效标志 `valid` 和延迟确认的首步 `lateStep`。
- 车体采用前、左、上坐标时使用 `Compass(forward=(1, 0, 0))`。`update` 返回从磁北顺时针量起的弧度，失效时返回 `None`，原因见 `reason`。

## 查询搜索方向

1. 创建 `MagneticRecovery()`。用 `robot(stamp_ns, yaw_odom_rad, heading_rad)` 输入车身在里程计坐标系中的逆时针偏航角与同拍磁航向。磁航向失效时仍传入 `None`。
2. 每次收到手机测量就调用 `phone(sample, arrival_ns)`，保留 `MagneticPDR.update` 的完整输出，包括无效样本。每次可靠的视觉定位调用 `anchor(stamp_ns, x, y, vx, vy)`。位置和速度在里程计坐标系中，单位分别为米和米每秒。
3. 按曝光时刻调用 `estimate(stamp_ns, camera_xyz, optical_yaw_rad)`。光心坐标用里程计系的米，镜头水平朝向用同坐标系的逆时针弧度。返回的 `bearingRad` 以镜头正前方为零、向右为正，单位为弧度。结束搜索后调用 `end_search(last_search_ns)` 清除本次及更早的视觉锚点。

`source` 为 `magnetic` 时，失锁后前 0.5 秒由视觉速度外推逐渐过渡到手机位移。手机数据过期、分段中断、两次磁北估计相差超过 15° 或对齐超过 12 秒时，估计退回 `visual`。缺少更早的视觉锚点或方向无法确定时，`source` 为 `none`，`bearingRad` 为 `None`。具体原因见 `reason`。

在本包目录运行独立单测

```sh
python3 -B -m unittest discover -s test -p 'test_magnetic_*.py'
```
