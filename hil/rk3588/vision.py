"""RKNN2 跟拍推理，CPU 图像预处理、DFL/NMS、掩码与位置编码。"""

import ctypes as ct
import math
import os
import time
from pathlib import Path

import cv2
import numpy as np

root = Path(os.environ["RKNN_MODEL_DIR"])
lib = ct.CDLL(str(Path(__file__).resolve().with_name("rknn_bridge.so")))
lib.model_open.argtypes = [
    ct.c_char_p,
    ct.c_uint,
    ct.c_uint,
    ct.POINTER(ct.c_size_t),
    ct.POINTER(ct.c_size_t),
]
lib.model_open.restype = ct.c_void_p
lib.model_run.argtypes = [ct.c_void_p, ct.POINTER(ct.c_void_p), ct.POINTER(ct.c_void_p)]
lib.model_run.restype = ct.c_int
lib.model_close.argtypes = [ct.c_void_p]


class Model:
    def __init__(self, name, inputs, outputs):
        self.ctx = lib.model_open(
            str(root / (name + ".rknn")).encode(),
            len(inputs),
            len(outputs),
            (ct.c_size_t * len(inputs))(*(int(np.prod(v)) for v in inputs)),
            (ct.c_size_t * len(outputs))(*(int(np.prod(v)) for v in outputs)),
        )
        if not self.ctx:
            raise RuntimeError(f"RKNN init failed {name}")
        self.inputs = inputs
        self.outputs = outputs

    def __call__(self, *arrays):
        if len(arrays) != len(self.inputs):
            raise ValueError("模型输入数量不匹配")
        a = [np.ascontiguousarray(x, dtype=np.float32) for x in arrays]
        if any(x.shape != shape for x, shape in zip(a, self.inputs)):
            raise ValueError("模型输入形状不匹配")
        b = [np.empty(shape, dtype=np.float32) for shape in self.outputs]
        rc = lib.model_run(
            self.ctx,
            (ct.c_void_p * len(a))(*(x.ctypes.data for x in a)),
            (ct.c_void_p * len(b))(*(x.ctypes.data for x in b)),
        )
        if rc:
            raise RuntimeError(f"RKNN inference failed {rc}")
        return b

    def close(self):
        if self.ctx:
            lib.model_close(self.ctx)
            self.ctx = None


def sigmoid(x):
    return 1 / (1 + np.exp(-np.clip(x, -80, 80)))


def decode(raw, shape, gain, left, top):
    xyxy, score, classes = [], [], []
    for tensor, stride in zip(raw, (8, 16, 32)):
        t = tensor[0]
        h, w = t.shape[1:]
        logits = t[:64].reshape(4, 16, h, w)
        e = np.exp(logits - logits.max(axis=1, keepdims=True))
        dist = (e * np.arange(16, dtype=np.float32)[None, :, None, None]).sum(axis=1) / e.sum(axis=1)
        xx, yy = np.meshgrid(np.arange(w, dtype=np.float32) + 0.5, np.arange(h, dtype=np.float32) + 0.5)
        boxes = np.stack((xx - dist[0], yy - dist[1], xx + dist[2], yy + dist[3]), axis=-1) * stride
        cls = sigmoid(t[64:])
        best = cls.max(axis=0)
        mask = best > 0.25
        xyxy.append(boxes[mask])
        score.append(best[mask])
        classes.append(cls.argmax(axis=0)[mask])
    boxes = np.concatenate(xyxy)
    scores = np.concatenate(score)
    ids = np.concatenate(classes)
    order = np.argsort(-scores)
    kept = []
    for i in order:
        if len(kept) >= 300:
            break
        if kept:
            k = np.asarray(kept)
            k = k[ids[k] == ids[i]]
            if len(k):
                overlap = np.maximum(
                    0, np.minimum(boxes[i, 2:], boxes[k, 2:]) - np.maximum(boxes[i, :2], boxes[k, :2])
                ).prod(axis=1)
                area = (boxes[:, 2:] - boxes[:, :2]).prod(axis=1)
                if np.any(overlap / (area[i] + area[k] - overlap + 1e-12) > 0.7):
                    continue
        kept.append(i)
    records = []
    for i in kept:
        box = boxes[i].copy()
        box[::2] = np.clip((box[::2] - left) / gain, 0, shape[1])
        box[1::2] = np.clip((box[1::2] - top) / gain, 0, shape[0])
        x, y, x2, y2 = box.tolist()
        records.append(
            dict(classId=int(ids[i]), score=float(scores[i]), bboxPixels=[x, y, x2 - x, y2 - y])
        )
    return records


# 同一 uint8 输入使用与原公式逐位一致的 float32 查表。
_channels = np.arange(3)
_normalize = (
    np.arange(256, dtype=np.float32)[:, None] / 255.0 - np.array([0.485, 0.456, 0.406], np.float32)
) / np.array([0.229, 0.224, 0.225], np.float32)


def crop(rgb, box, factor, size):
    x, y, w, h = box
    side = math.ceil(math.sqrt(w * h) * factor)
    x1 = round(x + w * 0.5 - side * 0.5)
    y1 = round(y + h * 0.5 - side * 0.5)
    x2 = x1 + side
    y2 = y1 + side
    left = max(0, -x1)
    right = max(x2 - rgb.shape[1] + 1, 0)
    top = max(0, -y1)
    bottom = max(y2 - rgb.shape[0] + 1, 0)
    im = cv2.copyMakeBorder(
        rgb[y1 + top : y2 - bottom, x1 + left : x2 - right],
        top,
        bottom,
        left,
        right,
        cv2.BORDER_CONSTANT,
    )
    mask = np.ones(im.shape[:2])
    mask[top : -bottom if bottom else None, left : -right if right else None] = 0
    im = cv2.LUT(cv2.resize(im, (size, size)), _normalize.reshape(256, 1, 3))
    mask = cv2.resize(mask, (size, size)).astype(bool)
    return im[None], size / side, mask


def geometry(mask, dims):
    # 对齐原版 F.interpolate 默认 nearest，及正余弦位置编码。
    h, w = dims
    sub = mask[np.arange(h) * mask.shape[0] // h][:, np.arange(w) * mask.shape[1] // w]
    return _position(sub.tobytes(), h, w)


from functools import lru_cache


@lru_cache(maxsize=16)
def _position(bits, h, w):
    # 位置编码只依赖下采样掩码。结果仅交给 concatenate，不修改缓存。
    sub = np.frombuffer(bits, dtype=bool).reshape(h, w)
    a = (~sub).astype(np.float32)
    yy = a.cumsum(axis=0)
    xx = a.cumsum(axis=1)
    yy = yy / (yy[-1:, :] + 1e-6) * 2 * np.pi
    xx = xx / (xx[:, -1:] + 1e-6) * 2 * np.pi
    scale = 10000 ** (2 * (np.arange(128, dtype=np.float32) // 2) / 128)

    def encode(v):
        p = v[:, :, None] / scale
        p[:, :, 0::2] = np.sin(p[:, :, 0::2])
        p[:, :, 1::2] = np.cos(p[:, :, 1::2])
        return p

    pos = np.concatenate((encode(yy), encode(xx)), axis=-1).reshape(h * w, 1, 256)
    return sub.reshape(1, -1).astype(np.float32), pos.astype(np.float32)


class Tracker:
    def __init__(self):
        self.yolo = Model(
            "yolo_logits", [(1, 640, 640, 3)], [(1, 144, 80, 80), (1, 144, 40, 40), (1, 144, 20, 20)]
        )
        self.backbones = {
            size: Model(
                f"stark_backbone_{size}", [(1, size, size, 3)], [(1, 256, size // 16, size // 16)]
            )
            for size in (128, 320)
        }
        self.transformer = Model(
            "stark_transformer", [(528, 1, 256), (1, 528), (528, 1, 256)], [(1, 1, 4), (1, 1, 1)]
        )
        self.state = None
        self.index = 0

    def detect(self, rgb):
        h, w = rgb.shape[:2]
        gain = min(640 / h, 640 / w)
        width, height = round(w * gain), round(h * gain)
        left, top = round((640 - width) / 2 - 0.1), round((640 - height) / 2 - 0.1)
        im = cv2.resize(rgb, (width, height))
        im = cv2.copyMakeBorder(
            im,
            top,
            640 - height - top,
            left,
            640 - width - left,
            cv2.BORDER_CONSTANT,
            value=(114, 114, 114),
        )
        return decode(self.yolo(im[None].astype(np.float32) / 255.0), rgb.shape, gain, left, top)

    def feature(self, rgb, box, size, factor):
        im, scale, mask = crop(rgb, box, factor, size)
        feature = self.backbones[size](im)[0].reshape(1, 256, -1).transpose(2, 0, 1)
        m, p = geometry(mask, (size // 16, size // 16))
        return (feature, m, p), scale

    def step(self, rgb, init_box=None):
        start = time.perf_counter()
        if self.state is None:
            detection = None
            if init_box is None:
                detection = self.detect(rgb)
                people = [d for d in detection if d["classId"] == 0]
                if not people:
                    raise RuntimeError("首帧无人物")
                init_box = people[0]["bboxPixels"]
            self.state = list(init_box)
            original, _ = self.feature(rgb, self.state, 128, 2.0)
            self.templates = [original, original]
            return dict(
                state="uninitialized",
                bbox=self.state.copy(),
                score=None,
                ms=(time.perf_counter() - start) * 1000,
                detection=detection,
            )
        self.index += 1
        search, scale = self.feature(rgb, self.state, 320, 5.0)
        before = time.perf_counter()
        merged = tuple(
            np.concatenate([a[i] for a in self.templates + [search]], axis=1 if i == 1 else 0)
            for i in range(3)
        )
        box, logit = self.transformer(*merged)
        score = float(sigmoid(logit.ravel()[0]))
        cx, cy, w, h = (box.reshape(-1, 4).mean(axis=0) * 320 / scale).tolist()
        x, y, old_w, old_h = self.state
        x1 = cx + x + 0.5 * old_w - 160 / scale - 0.5 * w
        y1 = cy + y + 0.5 * old_h - 160 / scale - 0.5 * h
        x2, y2 = x1 + w, y1 + h
        H, W = rgb.shape[:2]
        x1 = min(max(0, x1), W - 10)
        x2 = min(max(10, x2), W)
        y1 = min(max(0, y1), H - 10)
        y2 = min(max(10, y2), H)
        self.state = [x1, y1, max(10, x2 - x1), max(10, y2 - y1)]
        if self.index % 200 == 0 and score > 0.5:
            self.templates[1], _ = self.feature(rgb, self.state, 128, 2.0)
        return dict(
            state="tracked" if score > 0.25 else "lost",
            bbox=self.state.copy(),
            score=score,
            ms=(time.perf_counter() - start) * 1000,
            search_ms=(before - start) * 1000,
            transformer_and_post_ms=(time.perf_counter() - before) * 1000,
        )

    def close(self):
        self.yolo.close()
        self.transformer.close()
        for b in self.backbones.values():
            b.close()
