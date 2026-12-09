"""保留现有 YOLOv6n 导出格式和 SparseTrack 关联方式的图像适配。"""
from dataclasses import dataclass, replace
import math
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

    def __init__(self, single_person_reacquire=False, *, confirm_recovered=False):
        self.single_person_reacquire = single_person_reacquire
        self.confirm_recovered = confirm_recovered
        self.track_id = None
        self.candidate_id = None
        self.candidate_frames = 0
        self.status = "UNLOCKED"
        self._confirmation = None
        self._recovering = False
        self._last_observed = None
        self._bridge_frames = 0

    def interrupt(self):
        self._recovering = self.track_id is not None
        self.status = "LOST" if self._recovering else "UNLOCKED"
        self._confirmation = self._last_observed = self.candidate_id = None
        self.candidate_frames = self._bridge_frames = 0

    def select(self, tracks, boxes=(), scores=(), *, allow_coast=False):
        if self.confirm_recovered and self._recovering:
            return self._confirm(tracks, scores)
        if self.status == "COASTING":
            same = next((item for item in tracks if item.track_id == self.track_id), None)
            if same is None or same.confidence < .60 or not self._continuous(same, self._last_observed):
                self.interrupt()
                return self._confirm(tracks, scores)
        tracked = self._select_track(tracks)
        if tracked is not None:
            self._last_observed = tracked
            self._bridge_frames = 0
            self.status = "TRACKING"
            return tracked
        candidate = self._bridge_candidate(tracks, boxes, scores)
        if candidate is not None and self._bridge_frames < 3:
            self._bridge_frames += 1
            self._last_observed = candidate
            self.status = "TRACKING"
            return candidate
        if (self.confirm_recovered and allow_coast and self.status == "TRACKING"
                and self._last_observed is not None and self._last_observed.confidence >= .60
                and (candidate is not None or (len(tracks) == 0 and len(boxes) == 0))):
            # 只允许一拍短缺观测，不向外发送上一拍的人员框。
            self.status = "COASTING"
            return None
        if self.confirm_recovered and self.track_id is not None:
            self.interrupt()
        else:
            self._last_observed = None
            self.status = "LOST" if self.track_id is not None else "UNLOCKED"
        return None

    @staticmethod
    def _continuous(candidate, previous):
        height = candidate.xyxy[3]-candidate.xyxy[1]
        last_height = previous.xyxy[3]-previous.xyxy[1]
        return (.70*last_height <= height <= last_height/.70
                and math.dist(candidate.center, previous.center) <= .45*min(height, last_height))

    def _confirm(self, tracks, scores):
        candidate = tracks[0] if len(tracks) == 1 else None
        if (candidate is None or not candidate.confidence >= .60
                or sum(score >= .60 for score in scores) > 1
                or (candidate.track_id != self.track_id and not self.single_person_reacquire)):
            self.interrupt()
            return None
        previous = self._confirmation
        continuous = (previous is not None and previous.track_id == candidate.track_id
                      and self._continuous(candidate, previous))
        self._confirmation = candidate
        self.candidate_frames = self.candidate_frames+1 if continuous else 1
        self.status = "CONFIRMING"
        if self.candidate_frames < 3:
            return None
        self.track_id, self._last_observed = candidate.track_id, candidate
        self._confirmation = None
        self.candidate_frames = 0
        self._recovering = False
        self.status = "TRACKING"
        return candidate

    def _bridge_candidate(self, tracks, boxes, scores):
        previous = self._last_observed
        if (not self.single_person_reacquire or previous is None or len(tracks) > 1
                or len(boxes) != 1 or len(scores) != 1):
            return None
        box = tuple(map(float, boxes[0]))
        confidence = float(scores[0])
        if not all(map(math.isfinite, (*box, confidence))) or confidence < .70 or box[0] >= box[2]:
            return None
        observed = TrackedPerson(previous.track_id, confidence, box)
        # 单人仿真中用当前唯一高置信框覆盖短时关联中断。
        # 按相邻框高度约束位移，人物转向导致框宽变化时也可保持连续。
        return observed if self._continuous(observed, previous) else None

    def _select_track(self, tracks):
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
    def __init__(self, model: Path, tracker_root: Path, frame_hz: int = 5, *, single_person_reacquire=False,
                 confirm_recovered=False):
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
        self.confirm_recovered = confirm_recovered
        self.reset()

    def reset(self):
        self.tracker = self._tracker_type(self._settings, frame_rate=self.frame_hz)
        self.target = TargetLock(self.single_person_reacquire, confirm_recovered=self.confirm_recovered)
        self._camera_heading = None

    def _compensate_rotation(self, boxes, frame):
        fx, fy, cx, cy = frame.intrinsics
        centers = (boxes[:, :2]+boxes[:, 2:])*.5
        image_rays = (centers-(cx, cy))/(fx, fy)
        base_rays = np.column_stack((image_rays, np.ones(len(boxes)))) @ frame.base_from_optical.T
        camera_axis = frame.base_from_optical[:, 2]
        camera_yaw = math.atan2(camera_axis[1], camera_axis[0])
        heading = frame.pose[2]+camera_yaw
        if self._camera_heading is not None:
            heading = self._camera_heading+math.remainder(heading-self._camera_heading, math.tau)
        self._camera_heading = heading

        # 将像素中心转成 odom 对齐的方位角和仰角。只补偿旋转，不估计目标深度。
        # 关联沿用当帧检测框宽高，避免转动相机导致框中心在关联坐标中大幅跳变。
        directions = np.arctan2(base_rays[:, 1], base_rays[:, 0])-camera_yaw
        bearing = heading+(directions+math.pi) % math.tau-math.pi
        elevation = np.arctan2(base_rays[:, 2], np.hypot(base_rays[:, 0], base_rays[:, 1]))
        compensated_centers = np.column_stack((cx-fx*bearing, cy-fy*elevation))
        return boxes+np.tile(compensated_centers-centers, (1, 2))

    def update(self, rgb, *, frame=None, allow_coast=False):
        boxes, scores = detect_people(self.cv2, self.net, rgb)
        if frame is not None:
            return self._update_compensated(boxes, scores, frame, allow_coast=allow_coast)
        active = self.tracker.update(boxes, scores)
        height, width = rgb.shape[:2]
        tracks = []
        for track in active:
            if track.frame_id == self.tracker.frame_id and track.score >= .4:
                box = np.clip(track.tlbr, 0., (width, height, width, height))
                if box[0] < box[2] and box[1] < box[3]:
                    tracks.append(TrackedPerson(int(track.track_id), float(track.score), tuple(map(float, box))))
        return self.target.select(tracks, boxes, scores)

    def _update_compensated(self, boxes, scores, frame, *, allow_coast=False):
        association = self._compensate_rotation(boxes, frame)
        active = self.tracker.update(association, scores)
        matches = {}
        for track in active:
            if track.frame_id != self.tracker.frame_id or track.score < .4:
                continue
            # SparseTrack 保留本帧匹配检测的分数。分数相同才需要按关联空间距离区分。
            candidates = np.flatnonzero(scores == track.score)
            if not len(candidates):
                continue
            errors = np.sum((association[candidates]-track.tlbr)**2, axis=1)
            nearest = candidates[np.flatnonzero(np.isclose(errors, min(errors)))]
            if len(nearest) == 1:
                matches.setdefault(nearest[0], []).append(track)
        tracks = [TrackedPerson(int(matched[0].track_id), float(scores[index]), tuple(association[index]))
                  for index, matched in matches.items() if len(matched) == 1]
        target = self.target.select(tracks, association, scores, allow_coast=allow_coast)
        if target is None:
            return None
        # 对外使用真正的本帧检测框，视觉尺度和云台误差均在原始图像坐标系计算。
        observed = np.flatnonzero(np.all(association == target.xyxy, axis=1))
        return replace(target, xyxy=tuple(boxes[observed[0]])) if len(observed) == 1 else None
