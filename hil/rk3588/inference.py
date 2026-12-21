"""独立 RKNN2 模型服务，沿用上层现有请求与结果契约。"""

import argparse
import hashlib
import json
import os
import signal
import time
from pathlib import Path

import cv2
import numpy as np
from rk_cameraman_follow.perception.detector import select_person
from rk_cameraman_follow.perception.inference_server import serve
from rk_cameraman_follow.perception.tracker import configure, validate_frame
from vision import Tracker


class Session:
    def __init__(self, root, output):
        self.root = root.resolve()
        self.out = output.resolve()
        self.out.mkdir(parents=True, exist_ok=False)
        self.permitted = set()
        configure(self.out, self.permitted)
        self.tracker = Tracker()
        self.previous = self.selection = None
        self.sequence = 0
        self.used_runs = set()
        self.backend = "rknn2-cnn-int8"
        self.dtype = "mixed-int8-fp16"
        (self.out / "MODEL-LOAD.json").write_text(
            json.dumps(dict(device="rk3588-npu", backend=self.backend, models=4))
        )

    def reset(self):
        self.previous = self.selection = None
        self.tracker.state = None
        self.tracker.index = 0

    def process(self, request):
        frame = request["frame"]
        p = validate_frame(request, self.previous, self.root)
        self.permitted.add(p)
        try:
            data = p.read_bytes()
        finally:
            self.permitted.clear()
        if hashlib.sha256(data).hexdigest() != frame["imageSha256"]:
            raise ValueError("图像摘要不匹配")
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape != (frame["height"], frame["width"], 3):
            raise ValueError("图像尺寸不匹配")
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        start = time.perf_counter_ns()
        step = self.tracker.step(rgb)
        detection = None
        if self.selection is None:
            if frame["runId"] in self.used_runs:
                raise ValueError("重选需要新的会话编号")
            self.used_runs.add(frame["runId"])
            detection = {"detections": step["detection"]}
            self.selection = select_person(request, frame, step["detection"])
        self.previous = request
        self.sequence += 1
        public = step["bbox"] if step["state"] == "tracked" else None
        result = dict(
            schema="v1-model-result/0.1",
            runId=frame["runId"],
            frameIndex=frame["frameIndex"],
            shotEpoch=request["shotEpoch"],
            requestId=request["requestId"],
            imageSha256=frame["imageSha256"],
            sessionSequence=self.sequence,
            modelRunId=request.get("modelRunId", "inference_server"),
            model="stark",
            backend=self.backend,
            streamId=frame["streamId"],
            width=frame["width"],
            height=frame["height"],
            capturedAtSimSeconds=frame["capturedAtSimSeconds"],
            status="ok",
            error=None,
            actualDevice="rk3588-npu",
            dtype=self.dtype,
            serverStartedMonotonicNs=start,
            serverFinishedMonotonicNs=time.perf_counter_ns(),
            timing={
                "totalMs": step["ms"],
                "searchMs": step.get("search_ms"),
                "transformerPostMs": step.get("transformer_and_post_ms"),
            },
            selectionId=self.selection["selectionId"],
            logicalSubjectId=self.selection["logicalSubjectId"],
            state=step["state"],
            bboxPixels=public,
            rawBBox=step["bbox"],
            rawScore=step["score"],
            publicScoreStrictlyGreater=0.25,
            sourceFrameIndex=frame["frameIndex"],
            sourceTTLSeconds=0.4,
            initialization=step["state"] == "uninitialized",
            trackId=None,
            identityConfirmed=False,
            world=None,
            processingIndex=self.tracker.index,
            templateIntervals=[200],
        )
        reply = dict(op="frame", selection=self.selection, detection=detection, result=result)
        with (self.out / "frames.jsonl").open("a") as f:
            f.write(json.dumps(dict(frame=frame, reply=reply), allow_nan=False) + "\n")
        return reply


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--image-root", type=Path, required=True)
    a = p.parse_args()
    model = Session(a.image_root, a.out)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        serve(model, Path(os.environ["CAMERAMAN_MODEL_SOCKET"]))
    except KeyboardInterrupt:
        pass
    finally:
        model.tracker.close()
