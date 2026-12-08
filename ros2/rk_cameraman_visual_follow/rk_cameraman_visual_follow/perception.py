"""保留现有 YOLOv6n 导出格式和 SparseTrack 关联方式的图像适配。"""
from dataclasses import dataclass
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np


OUTPUT_NAMES = ("outputs", "281", "287", "294", "299", "305", "312", "317", "323")
DETECTION_THRESHOLD = .10
NMS_THRESHOLD = .45
IMAGE_SIZE = 640
TRACKER_REVISION = "499844f32c5bb2332f9811f26cd70cf4e517d4e7"


@dataclass(frozen=True)
class TrackedPerson:
    track_id: int
    confidence: float
    xyxy: tuple[float, float, float, float]

    @property
    def center(self):
        left, top, right, bottom = self.xyxy
        return (left+right)/2, (top+bottom)/2


class TargetLock:
    """优先保持原 ID，允许已声明的单人场景在丢失后重新锁定。"""

    def __init__(self, single_person_reacquire=False):
        self.single_person_reacquire = single_person_reacquire
        self.track_id = None
        self.candidate_id = None
        self.candidate_frames = 0

    def select(self, tracks):
        if self.track_id is None and len(tracks) == 1:
            self.track_id = tracks[0].track_id
        locked = next((track for track in tracks if track.track_id == self.track_id), None)
        if locked is not None or not self.single_person_reacquire or len(tracks) != 1 or tracks[0].confidence < .60:
            self.candidate_id, self.candidate_frames = None, 0
            return locked
        candidate = tracks[0]
        # 单人仿真中仍要求连续证据，避免一帧弱检测或歧义恢复运动。
        if candidate.track_id != self.candidate_id:
            self.candidate_id, self.candidate_frames = candidate.track_id, 0
        self.candidate_frames += 1
        if self.candidate_frames < 3:
            return None
        self.track_id = candidate.track_id
        self.candidate_id, self.candidate_frames = None, 0
        return candidate


def detect_people(cv2, net, rgb):
    height, width = rgb.shape[:2]
    scale = min(IMAGE_SIZE/width, IMAGE_SIZE/height)
    resized = cv2.resize(rgb, (round(width*scale), round(height*scale)), interpolation=cv2.INTER_LINEAR)
    left, top = (IMAGE_SIZE-resized.shape[1])//2, (IMAGE_SIZE-resized.shape[0])//2
    padded = np.full((IMAGE_SIZE, IMAGE_SIZE, 3), 114, dtype=np.uint8)
    padded[top:top+resized.shape[0], left:left+resized.shape[1]] = resized
    net.setInput(cv2.dnn.blobFromImage(padded, scalefactor=1/255, size=(IMAGE_SIZE, IMAGE_SIZE)))
    outputs = net.forward(OUTPUT_NAMES)

    boxes, scores = [], []
    for distances, confidence in zip(outputs[::3], outputs[1::3]):
        classes = confidence[0]
        ys, xs = np.where((classes[0] >= DETECTION_THRESHOLD) & (classes.argmax(axis=0) == 0))
        if not len(xs):
            continue
        stride = IMAGE_SIZE//distances.shape[-1]
        centers = np.stack((xs, ys), axis=1) + .5
        deltas = distances[0][:, ys, xs].T
        first = (centers-deltas[:, :2])*stride
        last = (centers+deltas[:, 2:])*stride
        boxes.extend(np.concatenate((first, last-first), axis=1).tolist())
        scores.extend(classes[0, ys, xs].tolist())

    detections, selected_scores = [], []
    if boxes:
        for index in np.asarray(cv2.dnn.NMSBoxes(boxes, scores, DETECTION_THRESHOLD, NMS_THRESHOLD)).ravel():
            x, y, w, h = boxes[index]
            xyxy = (np.array((x, y, x+w, y+h))-(left, top, left, top))/scale
            xyxy = np.clip(xyxy, 0., (width, height, width, height))
            if xyxy[0] < xyxy[2] and xyxy[1] < xyxy[3]:
                detections.append(xyxy)
                selected_scores.append(scores[index])
    return np.asarray(detections, dtype=float).reshape(-1, 4), np.asarray(selected_scores, dtype=float)


class PersonTracker:
    """接收 RGB8 图像，输出一个已锁定目标在当帧的检测框。"""
    def __init__(self, model: Path, tracker_root: Path, frame_hz: int = 5, *, single_person_reacquire=False):
        import cv2

        runtime = tracker_root/"sparsetrack-runtime"
        revision = runtime/"REVISION"
        if not revision.is_file() or revision.read_text().strip() != TRACKER_REVISION:
            raise ValueError(f"SparseTrack runtime {TRACKER_REVISION} is required at {runtime}")
        if not model.is_file():
            raise ValueError(f"YOLOv6n ONNX file not found at {model}")
        sys.path[:0] = [str(runtime.resolve()), str((tracker_root/"sparsetrack-deps").resolve())]
        from tracker.sparse_tracker import SparseTracker

        self.cv2 = cv2
        self.cv2.setNumThreads(2)
        self.net = cv2.dnn.readNetFromONNX(str(model))
        # 在开始接收实时帧前完成 OpenCV DNN 初始化。
        detect_people(self.cv2, self.net, np.zeros((240, 320, 3), dtype=np.uint8))
        self._tracker_type = SparseTracker
        self._settings = SimpleNamespace(track_thresh=.5, track_buffer=30, match_thresh=.75, mot20=False, val_ann="",
                                         down_scale=4, depth_levels=1, depth_levels_low=3, confirm_thresh=.8)
        self.frame_hz = frame_hz
        self.single_person_reacquire = single_person_reacquire
        self.reset()

    def reset(self):
        self.tracker = self._tracker_type(self._settings, frame_rate=self.frame_hz)
        self.target = TargetLock(self.single_person_reacquire)

    def update(self, rgb):
        boxes, scores = detect_people(self.cv2, self.net, rgb)
        active = self.tracker.update(boxes, scores)
        height, width = rgb.shape[:2]
        tracks = []
        for track in active:
            if track.frame_id == self.tracker.frame_id and track.score >= .4:
                box = np.clip(track.tlbr, 0., (width, height, width, height))
                if box[0] < box[2] and box[1] < box[3]:
                    tracks.append(TrackedPerson(int(track.track_id), float(track.score), tuple(map(float, box))))
        return self.target.select(tracks)
