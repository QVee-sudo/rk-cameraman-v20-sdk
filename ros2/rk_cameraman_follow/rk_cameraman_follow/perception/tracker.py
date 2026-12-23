"""复用冻结的 YOLO 和 STARK 推理实现，不加载 ROS 或仿真环境。"""

import hashlib
import json
import os
import sys
import time
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace

if __package__:
    from .detector import select_person
    from .recovery_policy import check_profile, configured_mode
else:
    from detector import select_person
    from recovery_policy import check_profile, configured_mode


def check_hash(path, expected):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != expected:
        raise ValueError(f"模型包文件校验失败 {path}")


def verify_assets(cfg):
    root = Path(cfg["frozenDir"])
    manifest = root / "MODEL-READY.json"
    check_hash(manifest, "3aed9602372921ef5fc121ea766de7b3f02924d5cfbb56c4093eccc6bedd43a1")
    ready = json.loads(manifest.read_bytes())
    for name in ("common.py", "protocol.py", "models.py", "device_source.py"):
        check_hash(root / name, ready["adapterSourceSha256"][name])
    check_hash(root / "config.json", ready["configSha256"])
    for kind in ("yolo", "stark"):
        check_hash(cfg[kind + "Weights"], ready["weights"][kind]["sha256"])
    return ready, json.loads((root / "config.json").read_bytes())


def validate_frame(request, previous, root):
    frame = request["frame"]
    idx = frame["frameIndex"]
    if (frame["schema"] != "v1-public-frame/0.1" or type(idx) is not int
            or type(request["shotEpoch"]) not in (str, int)
            or request["requestId"] != f"{frame['runId']}-{idx}"):
        raise ValueError("视觉请求与图像标识不一致")
    if previous is None:
        if idx != 0:
            raise ValueError("跟踪需要从第零帧初始化")
    else:
        last = previous["frame"]
        if (idx != last["frameIndex"] + 1 or request["shotEpoch"] != previous["shotEpoch"]
                or frame["runId"] != last["runId"] or frame["streamId"] != last["streamId"]
                or not frame["capturedAtSimSeconds"] > last["capturedAtSimSeconds"]):
            raise ValueError("图像序列中断、乱序或切换了会话")
    path = (root / frame["imagePath"]).resolve()
    if not path.is_relative_to(root) or path.suffix.lower() != ".png":
        raise ValueError("图像路径超出公开 RGB 目录")
    return path


def configure(out, permitted):
    for key in ("YOLO_CONFIG_DIR", "MPLCONFIGDIR", "TORCH_HOME", "TORCH_EXTENSIONS_DIR",
                "XDG_CACHE_HOME", "CUDA_CACHE_PATH", "TMPDIR", "TEMP", "TMP"):
        folder = out / "cache" / key
        folder.mkdir(parents=True)
        os.environ[key] = str(folder)
    os.environ.update(YOLO_AUTOINSTALL="false", OMP_NUM_THREADS="2",
                      MKL_NUM_THREADS="2", OPENBLAS_NUM_THREADS="1")

    # 维持原提供器的隔离范围，只允许读取当前请求的图像，运行输出全部写入会话目录。
    def audit(event, args):
        if event == "socket.connect":
            raise PermissionError("推理服务禁止主动联网")
        if event != "open" or not isinstance(args[0], (str, bytes)):
            return
        path = Path(os.fsdecode(args[0])).resolve()
        mode, flags = args[1:3]
        writing = ((isinstance(mode, str) and any(c in mode for c in "wax+"))
                   or (isinstance(flags, int) and flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC)))
        if writing and not path.is_relative_to(out):
            raise PermissionError(f"模型写入路径受限 {path}")
        if not writing and ("private" in path.parts
                            or path.suffix.lower() in (".png", ".jpg", ".jpeg") and path not in permitted):
            raise PermissionError("只能读取当前请求的公开 RGB")
    sys.addaudithook(audit)


class PersonTracker:
    def __init__(self, cfg, root, out):
        if not __debug__:
            raise RuntimeError("冻结模型校验需要开启 Python 断言")
        self.recovery_mode = configured_mode()
        self.recovery = None
        if self.recovery_mode != "off":
            if __package__:
                from .bearing_recovery import Recovery
            else:
                from bearing_recovery import Recovery
            self.recovery = Recovery("B")
        out.mkdir(parents=True, exist_ok=False)
        self.permitted = set()
        configure(out, self.permitted)
        ready, settings = verify_assets(cfg)
        sys.path.insert(0, cfg["frozenDir"])
        import cv2
        import numpy as np
        import torch

        from models import STARK, YOLO, Calls

        torch.set_num_threads(2)
        torch.set_num_interop_threads(1)
        torch.manual_seed(0)
        torch.set_grad_enabled(False)
        cv2.setNumThreads(1)
        cv2.ocl.setUseOpenCL(False)
        device = torch.device("cuda:0")
        torch.cuda.set_device(device)
        total = torch.cuda.get_device_properties(device).total_memory
        torch.cuda.set_per_process_memory_fraction(min(1., 3 * 1024**3 / total), device)
        torch.backends.cuda.matmul.allow_tf32 = False
        torch.backends.cudnn.allow_tf32 = False
        torch.backends.cudnn.benchmark = False
        torch.set_float32_matmul_precision("highest")

        self.root, self.out = root, out
        self.torch, self.np, self.cv2 = torch, np, cv2
        self.calls = Calls(torch, device, out / "top-events.jsonl")
        (out / "yolo").mkdir()
        (out / "stark").mkdir()
        yolo = SimpleNamespace(weights=Path(cfg["yoloWeights"]), device=str(device))
        stark = SimpleNamespace(weights=Path(cfg["starkWeights"]), device=str(device),
                                stark_source_root=Path(cfg["starkSource"]))
        with redirect_stdout(sys.stderr):
            self.detector = YOLO(yolo, settings["yolo"], ready, torch, cv2, np, out / "yolo", self.calls)
            self.stark = STARK(stark, settings["stark"], ready, torch, cv2, np, out / "stark", self.calls)
        self.previous = self.selection = None
        self.sequence = 0
        self.used_runs = set()
        weights = {key: ready["weights"][key]["sha256"] for key in ("yolo", "stark")}
        (out / "MODEL-LOAD.json").write_text(json.dumps(dict(
            device=str(device), torch=torch.__version__, weights=weights, modelLoads=2,
            source=dict(models=ready["adapterSourceSha256"]["models.py"], config=ready["configSha256"])
        ), indent=2))

    def reset(self):
        if self.recovery is not None:
            self.recovery.reset()
        self.previous = self.selection = None
        self.stark.initialized.clear()
        self.stark.failed.clear()
        self.stark.current = None
        tracker = self.stark.tracker
        tracker.z_dict1, tracker.z_dict_list = {}, []
        tracker.state, tracker.frame_id = None, 0

    def process(self, request):
        frame = request["frame"]
        path = validate_frame(request, self.previous, self.root)
        check_profile(request, self.recovery_mode)
        if self.recovery is not None:
            observation = self.recovery.validate(request, self.previous)
        self.permitted.add(path)
        try:
            data = path.read_bytes()
        finally:
            self.permitted.clear()
        if hashlib.sha256(data).hexdigest() != frame["imageSha256"]:
            raise ValueError("图像摘要不匹配")
        image = self.cv2.imdecode(self.np.frombuffer(data, self.np.uint8), self.cv2.IMREAD_COLOR)
        if image is None or image.shape != (frame["height"], frame["width"], 3):
            raise ValueError("图像尺寸不匹配")
        rgb = self.cv2.cvtColor(image, self.cv2.COLOR_BGR2RGB)
        context = dict(runId=frame["runId"], frameIndex=frame["frameIndex"], shotEpoch=request["shotEpoch"],
                       requestId=request["requestId"], imageSha256=frame["imageSha256"])
        self.calls.context = context
        detection = None
        if self.recovery is not None:
            before = dict(self.calls.counts)
            detector_ms = 0.
        start = time.perf_counter_ns()
        with self.torch.inference_mode(), redirect_stdout(sys.stderr):
            if self.selection is None:
                if frame["runId"] in self.used_runs:
                    raise ValueError("重选后需要新的会话编号")
                self.used_runs.add(frame["runId"])
                detection, _ = self.detector.process(rgb, frame)
                if self.recovery is not None:
                    detector_ms = (time.perf_counter_ns() - start) / 1e6
                self.selection = select_person(request, frame, detection["detections"])
            if self.recovery is None:
                output, timing = self.stark.process(rgb, frame, self.selection)
            else:
                output, timing, detection = self.recovery.step(
                    self, rgb, request, observation, detection, start, before, detector_ms)
                output["recoveryMode"] = self.recovery_mode
        self.previous = request
        self.sequence += 1
        result = dict(
            **context, schema="v1-model-result/0.1", sessionSequence=self.sequence,
            modelRunId=request.get("modelRunId", "inference_server"), model="stark",
            backend=self.stark.provenance["backend"], streamId=frame["streamId"],
            width=frame["width"], height=frame["height"], capturedAtSimSeconds=frame["capturedAtSimSeconds"],
            status="ok", error=None, actualDevice="cuda:0", dtype="float32",
            serverStartedMonotonicNs=start, serverFinishedMonotonicNs=time.perf_counter_ns(), timing=timing,
        ) | output
        reply = dict(op="frame", selection=self.selection, detection=detection, result=result)
        with (self.out / "frames.jsonl").open("a", encoding="utf-8") as log:
            log.write(json.dumps(dict(frame=frame, reply=reply), allow_nan=False) + "\n")
        return reply
