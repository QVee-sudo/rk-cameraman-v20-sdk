# 硬件在环接入

本页介绍底层运控在环。将视觉和导航部署到板端时，使用 [RK3588 视觉与导航在环](rk3588/README.md)。

## 底层运控在环

工作站运行 MuJoCo 物理、渲染和传感器仿真。使用 ROS 2 入口时，Nav2 也在工作站运行。板端每个控制周期接收 IMU、六轴编码器和运动指令，执行共享的状态估计、底盘及云台控制，返回六轴力矩。工作站按仿真电机限幅施加力矩，物理步进为 960 Hz，控制周期为 120 Hz。

```mermaid
flowchart LR
    O["键盘 · Python · ROS 2"] --> W["工作站 · MuJoCo"]
    W -->|IMU · 编码器 · 运动指令| B["板卡 · 状态估计与控制"]
    B -->|六轴力矩 · 估计状态| W
```

## 从仓库导出板端程序

在完成共用安装的工作站，从仓库根目录导出当前版本的控制源码和依赖清单。控制源码或机械配置更新后重新导出，板端启动会核对两端版本。 [工作站安装](../docs/sdk.md#安装与运行)

```bash
source .venv/bin/activate
python hil/export_worker.py build/v20-hil-worker.tar.gz
```

把归档传到板卡。ADB 用 `adb -s <设备> push`，SSH 用 `scp`。在板端解包到可写目录。例如，网络 ADB 可选 `/data/local/tmp/v20-hil`，SSH 可选用户目录下的 `v20-hil`。以下命令在板端执行，路径按板卡情况填写。

```bash
BUNDLE=/data/local/tmp/v20-hil
mkdir -p "$BUNDLE"
tar -xzf /path/to/v20-hil-worker.tar.gz -C "$BUNDLE"
python3 -m pip install --target "$BUNDLE/site" -r "$BUNDLE/requirements.txt"
```

板端使用 Python 3.10 或更高版本，以及与板端系统和架构匹配的 NumPy、SciPy 和 PyYAML。板端已有兼容依赖时可复用。离线板卡可预先下载对应的 wheel，再以 `--no-index --find-links` 安装到同一目录。

## 为个人板卡填写连接配置

```bash
mkdir -p hil/local
cp hil/board.example.yaml hil/local/board.yaml
```

日常提交共享模板。个人地址、用户名、路径和通信脚本参数放在被 Git 忽略的 `hil/local/`。板端目录应与解包位置一致，`python` 可填写板端解释器绝对路径。Linux 板端具备 `taskset` 时可选填 `cpu` 绑核。

| `transport` | `device` | 接入方式 |
| --- | --- | --- |
| `adb` | `adb devices` 显示的 USB 序列号 | 授权 USB 调试，工作站用本地 ADB 服务启动板端进程 |
| `adb` | `board.local:5555` | 启用板端网络 ADB，工作站使用该地址连接 |
| `ssh` | SSH Host 别名或 `user@host` | 使用本机 SSH 密钥和已校验的主机密钥，可另填 `port` |
| `stdio` | 使用 `command` 代替 `device` | 工作站执行命令数组，由该进程桥接自定义链路 |
| `loopback` | 留空 | 用本机独立 Python 进程验证协议、控制与步进 |

SSH 示例

```yaml
transport: ssh
device: v20-board
port: 22
bundle: /home/developer/v20-hil
python: /usr/bin/python3
```

若板卡只能用串口或自定义 TCP 服务，可通过 `stdio` 接入团队自己的桥接程序。工作站从桥接程序的 stdin 写请求、从 stdout 读响应。桥接程序按顺序传送换行分隔的 UTF‑8 JSON 帧，并和板端 `python3 -u -m rk_cameraman_sim.hil.worker` 的标准流相连。日志写 stderr。帧类型、序号、大小限制和源码指纹见 [协议源码](../src/rk_cameraman_sim/hil/wire.py) 与 [板端进程](../src/rk_cameraman_sim/hil/worker.py)。

```yaml
transport: stdio
command: ["/path/to/team-hil-bridge", "--device", "/dev/ttyUSB0"]
```

## 启用和验证

在已加载共用环境的工作站执行。平时省略 `hil` 参数即由工作站执行控制。

```bash
v20-sim --headless --seconds 1 --hil loopback
v20-sim --world track --headless --seconds 5 --hil hil/local/board.yaml
ros2 launch rk_cameraman_bringup simulation.launch.py hil:=hil/local/board.yaml
```

Python 可用 `Simulation(world="track", hil="hil/local/board.yaml")`。旧版 `--hil adb://HOST:PORT` 仍使用原板端默认目录。ROS 2 入口默认锁步。每一步先接收板端回包，再推进物理。SDK 的 `sim.time_s` 比 `sim.observation.time_s` 超前一个控制周期，ROS 2 按观测时刻对齐深度、云台图像、里程计和 TF。

通信失败时工作站将力矩清零并暂停。Python API 用 `sim.hil_status` 查询原因，`reset()` 后重新连接。ROS 2 联调启动在该故障下会退出，便于发现连线或版本问题。需要验证板卡能否实时执行时，在 SDK 命令上另加 `--hil-clock realtime`。实时模式要求板端应答在 6 ms 内，整步在 8.33 ms 内。实际时延需在各自板卡和传输方式下测量。
