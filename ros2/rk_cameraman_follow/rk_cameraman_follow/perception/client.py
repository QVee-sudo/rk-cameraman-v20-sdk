"""推理请求在工作线程中串行执行，只向模型提供云台 RGB。"""

import hashlib
import json
import os
import socket
from pathlib import Path

import numpy as np

from ..wire import nanos
from .recovery_policy import check_profile, check_reply, configured_mode


def write_png(path, rgb):
    """按既有协议对无损 RGB 编码，供推理服务校验帧摘要。"""
    import struct
    import zlib

    h, w, c = rgb.shape
    if c != 3 or str(rgb.dtype) != "uint8":
        raise ValueError("Native RGB8 required")

    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    raw = b"".join(b"\0" + rgb[y].tobytes() for y in range(h))
    Path(path).write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw))
        + chunk(b"IEND", b"")
    )


def process_capture(m, index, out, session, keep_frames=False, *, recovery=None, previous_accepted=False):
    mode = configured_mode()
    if (recovery is None) != (mode == "off"):
        raise ValueError("视觉客户端与找回配置不一致")
    rgb = np.frombuffer(bytes(m.rgb.data), dtype=np.uint8).reshape(m.rgb.height, m.rgb.step)
    rgb = rgb[:, : m.rgb.width * 3].reshape(m.rgb.height, m.rgb.width, 3).copy()
    path = out / "public/rgb" / f"{index:04d}.png"
    write_png(path, rgb)
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    frame = dict(
        schema="v1-public-frame/0.1",
        runId=session,
        streamId=session + "/rgb",
        frameIndex=index,
        imagePath=session + "/public/rgb/" + path.name,
        imageSha256=sha,
        width=m.rgb.width,
        height=m.rgb.height,
        capturedAtSimSeconds=nanos(m.header.stamp) / 1e9,
    )
    request = dict(
        op="frame",
        shotEpoch=1,
        requestId=f"{session}-{index}",
        selectionId=session + "/person",
        modelRunId=session + "/model",
        frame=frame,
    )
    try:
        if recovery is not None:
            request.update(recovery=recovery, recoveryMode=mode, previousAccepted=previous_accepted)
            check_profile(request, mode)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(20)
            client.connect(os.environ["CAMERAMAN_MODEL_SOCKET"])
            client.sendall((json.dumps(request, allow_nan=False) + "\n").encode())
            with client.makefile("rb") as stream:
                result = json.loads(stream.readline(1024 * 1024))["result"]
        if recovery is not None:
            check_reply(request, result)
        elif "recovery" in result or "recoveryMode" in result:
            raise ValueError("意外收到找回模型的结果")
    finally:
        if not keep_frames:
            path.unlink(missing_ok=True)
    return dict(
        capture=m,
        index=index,
        source_sim=nanos(m.header.stamp),
        source_wall=m.captured_steady_ns,
        bbox=result.get("bboxPixels"),
        result=result,
        imageSHA=sha,
        image=str(path.relative_to(out)) if keep_frames else None,
        **({"recovery_request": recovery} if recovery is not None else {}),
    )
