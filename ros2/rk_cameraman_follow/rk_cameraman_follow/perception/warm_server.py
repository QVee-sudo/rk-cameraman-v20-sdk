"""同进程预热已加载的 YOLO 和 STARK，通过就绪检查后才发布原模型服务。"""

import argparse
import hashlib
import json
import os
import signal
import sys
import time
from contextlib import redirect_stdout
from pathlib import Path

if __package__:
    from .inference_server import read_runtime, serve
    from .recovery_policy import configured_mode
else:
    # 模型解释器只继承模型依赖路径，直接执行本文件，不要求安装 ROS 包。
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from inference_server import read_runtime, serve
    from recovery_policy import configured_mode


_WIDTH, _HEIGHT = 320, 240
_BUDGET_NS = 800_000_000
_PER_ROUND = {"YOLO-forward": 1, "STARK-backbone": 2, "STARK-transformer": 1}


def _test_image(model):
    """仅在内存中生成并解码一幅与云台图像同规格的 PNG，无真实帧或标注。"""
    cv2, np = model.cv2, model.np
    image = np.full((_HEIGHT, _WIDTH, 3), 114, dtype=np.uint8)
    ok, png = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError("Cannot encode startup image")
    bgr = cv2.imdecode(png, cv2.IMREAD_COLOR)
    if bgr is None or bgr.shape != image.shape:
        raise RuntimeError("Invalid startup image")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), hashlib.sha256(png.tobytes()).hexdigest()


def _reset(model):
    model.reset()
    recovery = getattr(model, "recovery", None)
    if recovery is not None and (
            recovery.templates is not None or recovery.anchor is not None
            or recovery.previous_arrival is not None or recovery.provisional is not None
            or recovery.search.start is not None or recovery.search.attempt
            or recovery.search.previous is not None):
        raise RuntimeError("Startup left live recovery evidence")
    stark = model.stark
    stark.inputs.clear()
    stark.outputs.clear()
    stark.crops.clear()
    stark.prems = 0.
    tracker = stark.tracker
    if (model.previous is not None or model.selection is not None or model.sequence
            or model.used_runs or model.permitted or stark.initialized or stark.failed
            or stark.current is not None or tracker.z_dict1 or tracker.z_dict_list
            or tracker.state is not None or tracker.frame_id):
        raise RuntimeError("Startup left a live tracking session")


def _warm(model, report):
    # 冻结模型的 forward 钩子捕获的是同一 Calls 实例。单独记录启动事件，
    # 正式 top-events.jsonl、ordinal、会话编号及首帧选人均从原始状态开始。
    calls = model.calls
    if calls.counts or calls.completed or calls.context:
        raise RuntimeError("Warmup must precede every observation")
    original_path = calls.path
    calls.path = model.out / "warmup-events.jsonl"
    report.update(eventsFile=calls.path.name, warmupStartedMonotonicNs=time.monotonic_ns())
    try:
        rgb, digest = _test_image(model)
        report.update(imageSHA256=digest, inputShape=list(rgb.shape), decodedImages=1)
        with model.torch.inference_mode(), redirect_stdout(sys.stderr):
            for index in range(2):
                _reset(model)
                stream = f"startup-only/{index}"
                frame = dict(width=_WIDTH, height=_HEIGHT, streamId=stream, frameIndex=0)
                # 固定中央半幅只用于模板和搜索算子，检测输出不参加任何选人。
                selection = dict(selectionId=stream, logicalSubjectId="startup-only",
                                 streamId=stream, frameIndex=0,
                                 initBoxPixels=[_WIDTH / 4, _HEIGHT / 4, _WIDTH / 2, _HEIGHT / 2])
                calls.context = dict(phase="startup-warmup", round=index, runId="startup-only",
                                     frameIndex=0, requestId=stream, imageSha256=digest)
                start = time.monotonic_ns()
                model.detector.process(rgb, frame)
                init, _ = model.stark.process(rgb, frame, selection)
                calls.context = dict(calls.context, frameIndex=1)
                search, _ = model.stark.process(rgb, dict(frame, frameIndex=1), selection)
                end = time.monotonic_ns()
                report["rounds"].append(dict(index=index, startedMonotonicNs=start,
                                             finishedMonotonicNs=end, elapsedMs=(end - start) / 1e6))
                expected = {key: count * (index + 1) for key, count in _PER_ROUND.items()}
                if (calls.counts != expected or calls.completed != expected
                        or init["initialization"] is not True or search["initialization"] is not False
                        or init["processingIndex"] != 0 or search["processingIndex"] != 1):
                    raise RuntimeError("Incomplete YOLO / STARK startup cycle")
        report["checkCycleMs"] = (end - start) / 1e6
        if not 0 <= end - start <= _BUDGET_NS:
            raise RuntimeError("Second startup cycle exceeded the 800 ms observation budget")
    finally:
        report.update(forwardCounts=dict(calls.counts), forwardCompleted=dict(calls.completed),
                      nnForwards=sum(calls.counts.values()))
        calls.path = original_path
        calls.context = {}
        calls.counts.clear()
        calls.completed.clear()
        calls.ms = 0.
        _reset(model)
        report["trackingStateReset"] = True


def _load_ready(tracker, cfg, root, out):
    if out.exists():
        raise FileExistsError(out)
    report = dict(state="INFERENCE_NOT_READY", inferenceReady=False, trackingStateReset=False,
                  pid=os.getpid(), loadStartedMonotonicNs=time.monotonic_ns(),
                  budgetMs=_BUDGET_NS / 1e6, rounds=[], controlObservations=0, implicitWarmups=0)
    try:
        model = tracker(cfg, root, out)
        mode = getattr(model, "recovery_mode", "off")
        worker = getattr(model, "recovery", None)
        if mode != configured_mode() or (mode == "off") != (worker is None):
            raise RuntimeError("Recovery mode not loaded")
        if worker is not None and (worker.mode != "B" or worker.encoder is not None):
            raise RuntimeError("Expected the standard direction-only recovery worker")
        report["recoveryMode"] = mode
        report["loadFinishedMonotonicNs"] = time.monotonic_ns()
        _warm(model, report)
        report.update(state="INFERENCE_READY", inferenceReady=True)
        return model
    except BaseException as error:
        report["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        end = report["finishedMonotonicNs"] = time.monotonic_ns()
        load_end = report.get("loadFinishedMonotonicNs", end)
        report["loadMs"] = (load_end - report["loadStartedMonotonicNs"]) / 1e6
        report["warmupMs"] = (end - load_end) / 1e6
        report["totalMs"] = (end - report["loadStartedMonotonicNs"]) / 1e6
        if out.is_dir():
            with (out / "WARMUP.json").open("x", encoding="utf-8") as log:
                json.dump(report, log, indent=2, allow_nan=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, default=os.getenv(
        "RK_CAMERAMAN_MODEL_RUNTIME", "~/.config/rk_cameraman/model-runtime.json"))
    parser.add_argument("--image-root", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    argv = sys.argv[1:]
    args = parser.parse_args(argv[:argv.index("--ros-args")] if "--ros-args" in argv else argv)
    cfg = read_runtime(args.runtime.expanduser())
    address = Path(os.environ["CAMERAMAN_MODEL_SOCKET"])
    if address.exists():
        raise FileExistsError(address)
    if __package__ or os.getenv("RK_CAMERAMAN_INFERENCE_WORKER") != str(os.getpid()):
        env = dict(os.environ, RK_CAMERAMAN_INFERENCE_WORKER=str(os.getpid()),
                   PYTHONPATH=cfg["pythonpath"], PYTHONOPTIMIZE="0", CUDA_DEVICE_ORDER="PCI_BUS_ID")
        if "cudaVisibleDevices" in cfg:
            env["CUDA_VISIBLE_DEVICES"] = str(cfg["cudaVisibleDevices"])
        os.execve(cfg["python"], [cfg["python"], "-B", str(Path(__file__).resolve()), *argv], env)

    from tracker import PersonTracker

    model = _load_ready(PersonTracker, cfg, args.image_root.resolve(), args.out.resolve())
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        serve(model, address)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
