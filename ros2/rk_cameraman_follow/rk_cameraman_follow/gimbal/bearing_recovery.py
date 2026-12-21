"""失锁搜索方向。只有模型和失锁云台可读，不能生成视觉观测或底盘参考。"""

from collections import deque
import json
import math
import os

from .visual_servo import GimbalServo, SEARCH_HOLD_S, SEARCH_TIMEOUT_S


SEARCH_HINT_TTL_NS = 300_000_000
HISTORY_TTL_NS = 1_000_000_000


class BearingRecovery:
    """由节点的互斥回调组维护。送给工作线程的每个请求都是独立快照。"""

    # 两种搜索方式都交给同一个检测 + STARK 复核流程。
    mode = "B"

    @classmethod
    def from_env(cls, session):
        strategy = os.getenv("RK_FOLLOW_RECOVERY", "off")
        if strategy == "off":
            return None
        if strategy == "visual":
            return PhoneRecovery(session, strategy)
        if strategy != "magnetic":
            raise ValueError("RK_FOLLOW_RECOVERY must be off, visual or magnetic")

        simulated = os.getenv("RK_FOLLOW_SIM_MAGNETIC", "0")
        if simulated not in ("0", "1"):
            raise ValueError("RK_FOLLOW_SIM_MAGNETIC must be 0 or 1")
        style = os.getenv("RK_FOLLOW_MAGNETIC_STYLE", "nom") if simulated == "1" else "nom"
        return PhoneRecovery(session, strategy, simulated_robot=simulated == "1", style=style)

    def __init__(self, session):
        self.session = session
        self.rejected = 0
        self.history = None
        self.attempt = 0
        self.search_since = None
        self.depth_barrier = -1

    def clear(self, barrier):
        # 底盘恢复隔离屏障两侧不能共享方向。原会话的帧号和尝试号仍须单调。
        self.history = None
        self.depth_barrier = barrier

    def remember(self, stamp_ns, sight_yaw):
        # 仅在原视觉质量和相邻观测关联均通过后调用。方位为 odom 左正，绝不滚动续期。
        self.history = dict(source="history", stampNs=stamp_ns,
                            validUntilNs=stamp_ns + HISTORY_TTL_NS,
                            yawRad=sight_yaw, errorRad=math.radians(5.))

    def _prior(self, sample_ns, now_ns, barrier):
        # 只读取曝光前的历史。排队不能延长有效期。
        h = self.history
        if (h is not None and barrier < h["stampNs"] <= sample_ns
                and max(sample_ns, now_ns) < h["validUntilNs"]):
            return h
        return None

    def _wire(self, capture, hint):
        k = capture.camera_info.k
        req = dict(mode=self.mode, fx=float(k[0]), cx=float(k[2]), forceLost=False,
                   bearingRad=None, errorRad=None, source=None, stampNs=None, validUntilNs=None)
        if hint is not None:
            # 光学前向轴是行主序旋转的第三列。扣除同拍车身和云台偏转，得到图像右正角。
            matrix = capture.state.odom_from_optical
            x, y = matrix[2], matrix[6]
            if math.isfinite(x) and math.isfinite(y) and math.hypot(x, y) > 1e-8:
                req.update(bearingRad=math.remainder(math.atan2(y, x) - hint["yawRad"], math.tau),
                           errorRad=hint["errorRad"], source=hint["source"],
                           stampNs=hint["stampNs"], validUntilNs=hint["validUntilNs"])
        return req

    def review(self, row, eligible, now_ns):
        """时效判断沿用原图的双时钟。旧回复不能清空新历史或更新云台。"""
        reply = row["result"]["recovery"]
        phase, attempt = reply["phase"], reply["attempt"]
        if (phase not in ("tracking", "search", "pending", "recovered", "timeout")
                or type(attempt) is not int or attempt < 0
                or reply.get("mode", self.mode) != self.mode):
            raise ValueError("Invalid recovery phase or mode")
        request = row["recovery_request"]
        expires = request["validUntilNs"]
        live = expires is not None and max(now_ns, row["source_sim"]) < expires
        meta = dict(phase=phase, attempt=attempt, reason=reply.get("reason"),
                    trigger=reply.get("trigger"), hintUsed=reply.get("hintUsed"),
                    hintLive=live, request=request, rejectedHints=self.rejected,
                    reset=False, reject=None, servoTimeout=False)
        if not eligible:
            meta["reject"] = "INELIGIBLE_FRAME"
        elif attempt < self.attempt:
            meta["reject"] = "OLD_ATTEMPT"
        else:
            opening = attempt > self.attempt
            searching = phase in ("search", "pending", "timeout")
            # 如果首个恢复回复已过期，下一张 tracking 也必须重建运动和测距历史。
            meta["reset"] = opening or phase == "recovered" or (
                self.search_since is not None and not searching
            )
            self.attempt = attempt
            if searching:
                meta["reject"] = "NO_CONFIRMED_BOX"
                if opening or self.search_since is None:
                    self.search_since = row["source_sim"]
                elapsed = (row["source_sim"] - self.search_since) / 1e9
                meta["servoTimeout"] = phase == "timeout" or elapsed >= SEARCH_TIMEOUT_S
            elif phase == "recovered" and reply.get("hintUsed") and not live:
                meta["reject"] = "EXPIRED_RECOVERY_HINT"
            else:
                self.search_since = None
            if meta["reset"]:
                # 可能整个失锁区间都没有新鲜回复。接回首张仅可配对同拍深度。
                self.depth_barrier = row["source_sim"] - 1
            if meta["reject"] is not None or not row["bbox"]:
                self.depth_barrier = row["source_sim"]
        return meta


_PHONE_FIELDS = {"session", "seq", "stampNs", "arrivalNs", "xM", "yM", "epoch", "valid", "lateStep"}
_PHONE_TTL_NS = 500_000_000


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def _valid_step(packet):
    step = packet["lateStep"]
    return step is None or (
        packet["valid"] and type(step) is dict and step.keys() == {"stampNs", "eastM", "northM"}
        and type(step["stampNs"]) is int and 0 <= step["stampNs"] < packet["stampNs"]
        and _finite(step["eastM"]) and _finite(step["northM"]))


def _camera_xyz(capture):
    matrix = capture.state.odom_from_optical
    xyz = tuple(float(matrix[i]) for i in (3, 7, 11))
    return xyz if all(map(math.isfinite, xyz)) else None


def _distinct_keys(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate phone field")
    return obj


class PhoneRecovery(BearingRecovery):
    """失锁前从 RGB 框估计运动。失锁后可叠加手机的磁东、磁北累计位移。"""

    def __init__(self, session, strategy, *, simulated_robot=False, style="nom"):
        if strategy not in ("visual", "magnetic"):
            raise ValueError("Invalid search strategy")
        super().__init__(session)
        self.magnetic = strategy == "magnetic"
        self.simulated_robot = simulated_robot
        self.style = style
        # 保留历史回放日志的两个标识。算法选择只用 magnetic。
        self.arm, self.arm85 = ("P", "C") if self.magnetic else ("V", "V")
        self.packets = deque(maxlen=2048)
        self.observed = deque(maxlen=2048)
        self.pending_meta = None
        self.clear(-1)

    @property
    def topic(self):
        return "/follow/phone_obs" if self.magnetic else None

    def clear(self, barrier):
        super().clear(barrier)
        self.packets.clear()
        self.last_packet = self.search_since = None
        self.searching = False
        # A pre-barrier request may still be in flight. Keep its log snapshot until review.
        self._reset_motion()

    def _reset_motion(self):
        from .rgb_motion import Track
        self.observed.clear()
        if not self.magnetic:
            from .visual_estimator import VisualEstimator
            self.estimator = VisualEstimator()
        else:
            from .magnetic_adapter import MagneticInput
            self.estimator = MagneticInput(self.style, simulated_robot=self.simulated_robot)
        self.rgb_track = Track()
        self.last_anchor = self.rgb_update = self.ready_rgb = None

    def anchor_rgb(self, stamp_ns, bbox):
        """Called just inside the original successful associate() branch, before planning."""
        from .rgb_motion import Frame
        a, self.ready_rgb = self.ready_rgb, None
        if (a is None or a["stampNs"] != stamp_ns or self.history is None
                or self.history["stampNs"] != stamp_ns or self.searching):
            return
        fx, fy, cx, cy = a["rgbK"]
        width, height = a["rgbSize"]
        self.rgb_update = dict(stampNs=stamp_ns, reason="invalid_rgb_geometry")
        if (a["cameraXYZ"] is None or a["opticalPitchRad"] is None or len(bbox) != 4
                or not all(map(_finite, (*bbox, fx, fy, cx, cy))) or min(fx, fy, width, height) <= 0):
            return
        frame = Frame(stamp=stamp_ns, camera=a["cameraXYZ"], optical_yaw=a["opticalYawRad"],
                      pitch=a["opticalPitchRad"], fx=fx, fy=fy, cx=cx, cy=cy,
                      width=width, height=height, box=tuple(bbox), fresh=True, searching=False)
        anchor, reason = self.rgb_track.ingest(frame)
        self.rgb_update = dict(stampNs=stamp_ns, box=frame.box, reason=reason)
        if anchor is not None:
            t, x, y, vx, vy = anchor
            if t != stamp_ns or not self.estimator.anchor(*anchor):
                raise ValueError("Invalid RGB motion anchor")
            self.last_anchor = dict(stampNs=t, source="rgb", x=x, y=y, vx=vx, vy=vy)

    def receive(self, text, now_ns, barrier):
        try:
            m = json.loads(text, object_pairs_hook=_distinct_keys) if len(text) <= 4096 else None
            last = self.last_packet
            if (self.magnetic and isinstance(m, dict)
                    and m.keys() == _PHONE_FIELDS and m["session"] == self.session
                    and all(type(m[k]) is int and 0 <= m[k] < 2**63
                            for k in ("seq", "stampNs", "arrivalNs", "epoch"))
                    and m["seq"] >= 1 and type(m["valid"]) is bool
                    and barrier < m["stampNs"] <= m["arrivalNs"] <= now_ns + SEARCH_HINT_TTL_NS
                    and _finite(m["xM"]) and _finite(m["yM"]) and _valid_step(m)
                    and (last is None or (m["seq"] > last["seq"] and m["stampNs"] > last["stampNs"]
                         and m["arrivalNs"] >= last["arrivalNs"]
                         and m["epoch"] >= last["epoch"]))):
                if len(self.packets) == self.packets.maxlen:
                    self.rejected += 1
                self.packets.append((m, now_ns))
                self.last_packet = m
                return True
        except (ValueError, TypeError, OverflowError, RecursionError):
            pass
        self.rejected += 1
        return False

    def _observe(self, sample_ns, barrier):
        events = []
        while (self.packets and self.packets[0][0]["arrivalNs"] <= sample_ns
               and self.packets[0][1] <= sample_ns):
            packet, received = self.packets.popleft()
            stamp = packet["stampNs"]
            event = dict(packet=packet, receivedSimNs=received, packetAgeNs=sample_ns-stamp,
                         arrivalAgeNs=sample_ns-packet["arrivalNs"], observed=False)
            if stamp <= barrier:
                event["reason"] = "barrier"
            elif not packet["valid"]:
                # Even a late boundary must break continuity. Never use its XY.
                self.observed.clear()
                self.estimator.observe(packet)
                event["reason"] = "invalid_segment"
            elif sample_ns - stamp > _PHONE_TTL_NS:
                self.observed.clear()
                self.estimator.observe(packet, expired=True)
                event["reason"] = "expired_packet"
            else:
                # East/north endpoints need no historical camera pose.
                if self.observed and self.observed[-1]["epoch"] != packet["epoch"]:
                    self.observed.clear()
                event["observed"] = self.estimator.observe(packet)
                if not event["observed"]:
                    event["reason"] = "filter_rejected"
                else:
                    self.observed.append(packet)
            events.append(event)
        return events

    def _estimate(self, sample_ns, xyz, optical_yaw):
        if not self.magnetic:
            return self.estimator.estimate(sample_ns, xyz)
        result = self.estimator.estimate(sample_ns, xyz, optical_yaw)
        stamp = result["packetNs"]
        if stamp is None and not result.get("usedPhone"):
            return result
        # A fresh wire timestamp cannot extend the lifetime of the displacement.
        if (self.magnetic and result.get("usedPhone") is True and type(stamp) is int
                and self.last_anchor["stampNs"] < stamp <= sample_ns
                and sample_ns - stamp <= _PHONE_TTL_NS
                and any(p["stampNs"] == stamp and p["arrivalNs"] == result.get("arrivalNs")
                        and p["seq"] == result.get("lastSeq") for p in self.observed)):
            return result
        # Use only the RGB anchor in a fresh estimator if provenance fails.
        from .magnetic_recovery import MagneticRecovery
        visual = MagneticRecovery()
        a = self.last_anchor
        visual.anchor(a["stampNs"], a["x"], a["y"], a["vx"], a["vy"])
        return dict(visual.estimate(sample_ns, xyz, optical_yaw), reason="phone_provenance_fallback",
                    fallback=True, lastSeq=None, usedPhone=False)

    def request(self, capture, index, sample_ns, now_ns, barrier):
        self.ready_rgb = None
        # The bridge looks up the optical transform at the RGB stamp. Reject mixed snapshots.
        for msg in (capture, capture.rgb, capture.camera_info, capture.state, capture.state.joints):
            stamp = msg.header.stamp
            if stamp.sec * 1_000_000_000 + stamp.nanosec != sample_ns:
                raise ValueError("Mixed RGB capture timestamps")
        xyz = _camera_xyz(capture)
        matrix = capture.state.odom_from_optical
        x, y = matrix[2], matrix[6]
        optical_yaw = (math.atan2(y, x) if math.isfinite(x) and math.isfinite(y)
                       and math.hypot(x, y) > 1e-8 else None)
        pitch = (math.atan2(matrix[10], math.hypot(x, y))
                 if optical_yaw is not None and math.isfinite(matrix[10]) else None)
        k = capture.camera_info.k
        robot = (self.estimator.robot(sample_ns, capture.state.odometry)
                 if self.magnetic else None)
        audit = dict(arm=self.arm, arm85=self.arm85, stampNs=sample_ns, robot=robot,
                     searching=self.searching, cameraXYZ=xyz,
                     opticalYawRad=optical_yaw, opticalPitchRad=pitch,
                     rgbK=tuple(float(k[i]) for i in (0, 4, 2, 5)),
                     rgbSize=(capture.rgb.width, capture.rgb.height), rgbUpdate=self.rgb_update,
                     anchor=self.last_anchor, anchorNs=self.last_anchor and self.last_anchor["stampNs"],
                     packetNs=None, arrivalNs=None, lastSeq=None, usedPhone=False,
                     x=None, y=None, yawRad=None, source=None, issuedNs=now_ns,
                     phone=self._observe(sample_ns, barrier))
        hint = None
        if not self.searching:
            # The worker tests 'sim' for drift even during normal tracking. Never send it here.
            hint = self._prior(sample_ns, now_ns, barrier)
            audit["reason"] = "common_history" if hint else "no_history"
            if hint:
                audit["source"] = "history"
        elif xyz is None or self.last_anchor is None:
            audit["reason"] = "missing_pose" if xyz is None else "no_visual_anchor"
        elif self.magnetic and optical_yaw is None:
            audit["reason"] = "undefined_optical_yaw"
        elif max(now_ns, sample_ns) >= sample_ns + SEARCH_HINT_TTL_NS:
            audit["reason"] = "stale_frame"
        else:
            result = self._estimate(sample_ns, xyz, optical_yaw)
            audit["estimate"] = result
            for key in ("anchorNs", "packetNs", "x", "y", "reason", "lastSeq", "arrivalNs"):
                audit[key] = result.get(key)
            yaw = result["yawRad"]
            uses_phone = audit["usedPhone"] = audit["packetNs"] is not None
            if (_finite(yaw) and audit["anchorNs"] == self.last_anchor["stampNs"]
                    and barrier < audit["anchorNs"] < sample_ns
                    and (not uses_phone or barrier < audit["packetNs"] <= audit["arrivalNs"] <= sample_ns)):
                # 'sim' is the legacy worker wire type, not the provenance of this estimate.
                hint = dict(source="sim", stampNs=sample_ns, validUntilNs=sample_ns + SEARCH_HINT_TTL_NS,
                            yawRad=yaw, errorRad=math.radians(5.))
                audit["source"] = "phone" if uses_phone else "visual_odometry"
        req = self._wire(capture, hint)
        if req["bearingRad"] is not None:
            audit["yawRad"] = hint["yawRad"]
        elif hint is not None:
            audit.update(reason="undefined_optical_yaw", source=None)
        audit.update(valid=req["bearingRad"] is not None, bearingRad=req["bearingRad"],
                     validUntilNs=req["validUntilNs"], workerSource=req["source"])
        for key in ("anchor", "packet", "arrival"):
            t = audit[key + "Ns"]
            audit[key + "AgeNs"] = sample_ns - t if t is not None else None
        self.pending_meta = index, audit
        return req

    def review(self, row, eligible, now_ns):
        index, audit = self.pending_meta
        if index != row["index"] or audit["stampNs"] != row["source_sim"]:
            raise ValueError("Recovery request/reply mismatch")
        self.pending_meta = None
        meta = super().review(row, eligible, now_ns)
        meta["p83"] = audit
        # A stale recovered reply still means the worker has already returned to tracking.
        # Close the estimate gate even though that reply cannot update vision or steering.
        self.searching = bool(eligible and meta["reject"] != "OLD_ATTEMPT"
                              and meta["phase"] in ("search", "pending"))
        if ((audit["searching"] and not self.searching) or meta["phase"] == "recovered"
                or (meta["reset"] and not self.searching)):
            # Do not connect two loss episodes with an old phone alignment.
            self._reset_motion()
        elif (eligible and meta["reject"] is None and meta["phase"] == "tracking"
              and not audit["searching"] and row["bbox"]):
            self.ready_rgb = audit
        return meta


class BearingServo(GimbalServo):
    """只有失锁、停稳、经过保持期且尚未超时才按方向引导水平轴。"""

    bearing_right = None
    timed_out = False

    def _lost_goal(self, time_s, dt, measured_rad, search_allowed):
        if self.timed_out:
            return "SEARCH_EXHAUSTED", measured_rad
        if (self.bearing_right is None and self._last is not None
                and self._last.state == "BEARING_SEARCH" and not self._last_bearing_rad):
            return "LOST", measured_rad
        if self.bearing_right is None or self._lost_at_s is None:
            return super()._lost_goal(time_s, dt, measured_rad, search_allowed)
        elapsed = time_s - self._lost_at_s
        yaw, pitch = self._last.target_rad
        if elapsed >= SEARCH_TIMEOUT_S - 1e-9 or self._last.state == "SEARCH_EXHAUSTED":
            return "SEARCH_EXHAUSTED", (measured_rad[0], pitch)
        if elapsed <= SEARCH_HOLD_S or self.loss_strategy == "hold":
            return "LOST", (yaw, pitch)
        if not search_allowed:
            return "LOST", (measured_rad[0], pitch)
        # 编码器 yaw 左正。沿原搜索速率限制靠近请求，外层 update 仍执行机械角度限幅。
        step = min(1.2, self.rate_limits_rad_s[0]) * min(dt, elapsed - SEARCH_HOLD_S)
        lead = self.lead_rad[0]
        delta = measured_rad[0] - self.bearing_right - yaw
        goal = yaw + max(-step, min(delta, step))
        goal = max(measured_rad[0] - lead, min(goal, measured_rad[0] + lead))
        return "BEARING_SEARCH", (goal, pitch)
