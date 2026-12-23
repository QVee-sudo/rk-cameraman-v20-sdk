"""校验参考身份、顺序与双时钟有效期，按里程计确认停车。"""

import copy
import hashlib
import json
import math


def digest(value):
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def ns(ms):
    return round(ms * 1e6)


def observation_fresh(cfg, sim_age, wall_age):
    return (0 <= sim_age <= ns(cfg["observation_sim_ms"]) and wall_age >= 0
            and (cfg.get("visual_lockstep") is True or wall_age <= ns(cfg["observation_wall_ms"])))


def valid_reference(r, ctx, cfg, sim, wall):
    try:
        if r["context"] != ctx:
            return False
        if r["action"] not in [0, 1, 2] or type(r["sequence"]) is not int or r["sequence"] < 1:
            return False
        if r["action"] != 0:
            return True
        if not r["source_sim"] <= r["issued_sim"] <= sim + 50_000_000 or not sim < r["expires_sim"]:
            return False
        if not r["source_wall"] <= r["issued_wall"] <= wall:
            return False
        # Keep the original wire timestamps and bounds. Only a paused simulator
        # may outlive the steady deadline while its ROS lease is still valid.
        if cfg.get("visual_lockstep") is not True and not wall < r["expires_wall"]:
            return False
        if cfg.get("reference_lease_policy") != "execution_v1":
            if r["expires_sim"] > r["source_sim"] + ns(cfg["observation_sim_ms"]):
                return False
            if r["expires_wall"] > r["source_wall"] + ns(cfg["observation_wall_ms"]):
                return False
        # 接收新参考时验证实际源观测年龄，保留原观测有效期。
        if sim - r["source_sim"] > ns(cfg["observation_sim_ms"]):
            return False
        if cfg.get("visual_lockstep") is not True and wall - r["source_wall"] > ns(cfg["observation_wall_ms"]):
            return False
        if not r["issued_sim"] < r["expires_sim"] <= r["issued_sim"] + ns(cfg["reference_sim_ms"]):
            return False
        if not r["issued_wall"] < r["expires_wall"] <= r["issued_wall"] + ns(cfg["reference_wall_ms"]):
            return False
        if not 2 <= len(r["path"]) <= 256 or any(
            len(p) != 3 or any(not math.isfinite(x) for x in p) for p in r["path"]
        ):
            return False
        if not 0 < r["speed_limit"] <= cfg["max_speed_m_s"] + 1e-8:
            return False
        # 可选的组合参考保留原协议限幅。湖滨跟拍通过独立的云台话题执行。
        if r["has_gimbal"] and (
            len(r["gimbal"]) != 2
            or not all(math.isfinite(x) for x in r["gimbal"])
            or abs(r["gimbal"][0]) > 0.350001
            or abs(r["gimbal"][1]) > 0.120001
        ):
            return False
        return True
    except (KeyError, TypeError, ValueError):
        return False


class ReferenceAuthority:
    def __init__(self, ctx, cfg):
        self.ctx = ctx
        self.cfg = cfg
        self.active = None
        self.last = None
        self.high = 0
        self.ledger = {}
        self.stopped = False
        self.last_sim = -1
        self.last_source_sim = -1

    def clock(self, sim):
        if sim < self.last_sim:
            self.active = None
            self.stopped = True
        self.last_sim = max(sim, self.last_sim)

    def receive(self, r, sim, wall):
        self.clock(sim)
        if not valid_reference(r, self.ctx, self.cfg, sim, wall):
            return "REJECTED_CONTEXT_OR_EXPIRY"
        manual = self.cfg.get("manual_session", False)
        if manual and r["id"] != f"{self.ctx['boot']}/{r['sequence']}":
            return "REJECTED_ID_SEQUENCE"
        sha = digest(r)
        if r["id"] in self.ledger:
            if self.ledger[r["id"]] != sha:
                self.active = None
                return "REJECTED_ID_MUTATION"
            return "DUPLICATE_NO_RENEWAL"
        if r["sequence"] <= self.high:
            return "REJECTED_OLD_SEQUENCE"
        if self.stopped and r["action"] == 0:
            return "REJECTED_NEW_CONTEXT_REQUIRED"
        if (self.cfg.get("reference_lease_policy") == "execution_v1"
                and r["action"] == 0 and r["source_sim"] <= self.last_source_sim):
            return "REJECTED_OLD_OBSERVATION"
        if len(self.ledger) >= 2048:
            if not manual:
                self.active = None
                self.stopped = True
                return "REJECTED_LEDGER_BOUND"
            # 人工会话的请求 ID 绑定到顺序号，移出账本的旧请求仍受 high 拦截。
            del self.ledger[next(iter(self.ledger))]
        self.high = r["sequence"]
        self.ledger[r["id"]] = sha
        self.last = copy.deepcopy(r)
        if r["action"] != 0:
            self.active = None
            self.stopped = r["action"] == 2
            return "STOP" if self.stopped else "REVOKED"
        self.last_source_sim = r["source_sim"]
        self.active = copy.deepcopy(r)
        return "ACCEPTED"

    def current(self, sim, wall):
        self.clock(sim)
        # 参考接收时已验证来源及路径。持续执行仅检查约定的路径期限；
        # 明确撤销、会话终止、时钟回退仍即时失效。
        if self.active and (sim >= self.active["expires_sim"] or (
                self.cfg.get("visual_lockstep") is not True and wall >= self.active["expires_wall"])):
            self.active = None
        return self.active


class StopObserver:
    def __init__(self, cfg):
        self.cfg = cfg
        self.last_seq = -1
        self.start_sim = self.start_wall = None
        self.confirmed = False

    def update(self, s, sim, wall):
        fresh = bool(
            s
            and s["valid"]
            and 0 <= sim - s["sim"] <= ns(self.cfg["state_sim_ms"])
            and 0 <= wall - s["wall"]
            and (self.cfg.get("visual_lockstep") is True
                 or wall - s["wall"] <= ns(self.cfg["feedback_timeout_ms"]))
        )
        if not fresh:
            self.start_sim = self.start_wall = None
            self.confirmed = False
            return False
        if s["seq"] <= self.last_seq:
            return self.confirmed
        self.last_seq = s["seq"]
        quiet = (
            abs(s["v"]) <= self.cfg["stop_speed_m_s"]
            and abs(s["lateral"]) <= self.cfg["stop_speed_m_s"]
            and abs(s["yaw"]) <= self.cfg["stop_yaw_rad_s"]
        )
        if not quiet:
            self.start_sim = self.start_wall = None
            self.confirmed = False
            return False
        if self.start_sim is None:
            self.start_sim = s["sim"]
            self.start_wall = s["wall"]
        self.confirmed = sim - self.start_sim >= ns(
            self.cfg["stop_confirm_ms"]
        ) and (self.cfg.get("visual_lockstep") is True
               or wall - self.start_wall >= ns(self.cfg["stop_confirm_ms"]))
        return self.confirmed
