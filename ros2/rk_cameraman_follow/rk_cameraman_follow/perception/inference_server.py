"""独立模型进程。从 Unix 域套接字接收已绑定帧号和摘要的 RGB 请求。"""

import argparse
import json
import os
import signal
import socket
import sys
from pathlib import Path


def read_runtime(path):
    """资产相对配置文件定位。保留解释器符号链接，以便识别虚拟环境。"""
    cfg = json.loads(path.read_text(encoding="utf-8"))

    def absolute(value):
        return str(path.absolute().parent / Path(value).expanduser())

    # 兼容团队已分发的 YOLO + STARK 资产目录。
    cfg.setdefault("frozenDir", "payload/src/adapters/vision/camp-ros/frozen")
    for key in ("python", "frozenDir", "starkSource", "yoloWeights", "starkWeights"):
        cfg[key] = absolute(cfg[key])
    extra = cfg.get("pythonpath", cfg.get("originalFullEnvironment", {}).get("PYTHONPATH", ""))
    cfg["pythonpath"] = os.pathsep.join(absolute(p) for p in extra.split(os.pathsep) if p)
    return cfg


def serve(model, path):
    # 启动器以套接字可见作为就绪信号。先监听再原子发布，避免首帧连接被拒绝。
    pending = path.with_name(f".{path.name}.{os.getpid()}")
    with socket.socket(socket.AF_UNIX) as server:
        server.bind(str(pending))
        try:
            pending.chmod(0o600)
            server.listen(1)
            path.hardlink_to(pending)
        finally:
            pending.unlink(missing_ok=True)
        try:
            while True:
                client, _ = server.accept()
                with client, client.makefile("rb") as stream:
                    client.settimeout(35)
                    raw = stream.readline(65536)
                    if not raw:
                        continue
                    if not raw.endswith(b"\n"):
                        raise ValueError("推理请求超过长度限制")
                    request = json.loads(raw)
                    op = request["op"]
                    if op == "close":
                        reply = dict(op=op, complete=True)
                    elif op == "reset":
                        model.reset()
                        reply = dict(op=op, waitingInitialization=True)
                    elif op == "frame":
                        reply = model.process(request)
                    else:
                        raise ValueError("未知推理请求")
                    client.sendall((json.dumps(reply, allow_nan=False) + "\n").encode())
                    if op == "close":
                        return
        finally:
            path.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, default=os.getenv(
        "RK_CAMERAMAN_MODEL_RUNTIME", "~/.config/rk_cameraman/model-runtime.json"))
    parser.add_argument("--image-root", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    argv = sys.argv[1:]
    args = parser.parse_args(argv[:argv.index("--ros-args")] if "--ros-args" in argv else argv)
    path = args.runtime.expanduser()
    if not path.is_file():
        parser.error(f"找不到视觉模型配置 {path}，请按 models/README.md 配置模型环境。")
    cfg = read_runtime(path)
    address = Path(os.environ["CAMERAMAN_MODEL_SOCKET"])
    if address.exists():
        raise FileExistsError(f"推理套接字已存在 {address}")
    if os.getenv("RK_CAMERAMAN_INFERENCE_WORKER") != str(os.getpid()):
        # 复用进程号，ROS 关闭时信号直接送达模型进程。仅加载模型环境中的 Python 依赖。
        env = dict(os.environ, RK_CAMERAMAN_INFERENCE_WORKER=str(os.getpid()),
                   PYTHONPATH=cfg["pythonpath"], PYTHONOPTIMIZE="0", CUDA_DEVICE_ORDER="PCI_BUS_ID")
        if "cudaVisibleDevices" in cfg:
            env["CUDA_VISIBLE_DEVICES"] = str(cfg["cudaVisibleDevices"])
        os.execve(cfg["python"], [cfg["python"], "-B", __file__, *argv], env)

    from tracker import PersonTracker

    model = PersonTracker(cfg, args.image_root.resolve(), args.out.resolve())
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        serve(model, address)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
