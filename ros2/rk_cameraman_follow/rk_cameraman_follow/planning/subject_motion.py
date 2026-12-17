"""按同一主体的采集时间维护测距比例和 K0 水平运动状态。"""

from dataclasses import dataclass
from statistics import median

import numpy as np


@dataclass(frozen=True)
class RangeDecision:
    method: str
    z: float | None
    sigma: float | None
    cap: float
    age: float | None
    anchors: int


def gap_limit(age):
    """P59 的缺深限速，单位 m/s。"""
    if age is None or age >= 5.:
        return 0.
    if age <= .8:
        return 1.
    if age < 2.:
        return 1. - (age - .8) / 3.
    return .6 * min(1., 5. - age)


class RangeSwitch:
    """移植 P59 switch.py 的校准版。每次换人、失锁或长间隔重新构造。"""

    def __init__(self, max_speed_m_s):
        self.max_speed = max_speed_m_s
        self.history = []
        self.last_depth_ns = self.last_rgb_ns = None
        self.cap = 0.

    def update(self, rgb_ns, box_height, fy, intact, *, depth_ns, depth_z, was_confirmed):
        if depth_z is not None:
            self.last_depth_ns = depth_ns
            if intact:
                self.history.append((depth_ns, depth_z * box_height / fy))
        last = self.last_depth_ns
        # 缺深时冻结校准窗的右端点。独立相机用原深度戳判断年龄。
        self.history = [(t, v) for t, v in self.history
                        if last - t <= 1_000_000_000 and rgb_ns - t <= 5_000_000_000]
        age = None if last is None else (rgb_ns - last) / 1e9
        if depth_z is not None:
            method, z, sigma = "depth", depth_z, 0.
        elif not intact:
            method, z, sigma = "bearing", None, None
        elif len(self.history) >= 5:
            z = median(value for _, value in self.history) * fy / box_height
            method, sigma = "recent", .055
        else:
            method, z, sigma = "prior", 1.70 * fy / box_height, None

        # 首次确认仍按原起步上限。缺深立即回落，恢复时从上帧实际限额爬升。
        if method == "depth" and was_confirmed:
            cap = self.max_speed
        elif method in ("depth", "recent"):
            cap = min(self.max_speed, gap_limit(age))
        else:
            cap = 0.
        if self.last_rgb_ns is not None:
            cap = min(cap, self.cap + (rgb_ns - self.last_rgb_ns) / 1e9)
        self.cap, self.last_rgb_ns = cap, rgb_ns
        return RangeDecision(method, z, sigma, cap, age, len(self.history))


class HorizontalK0:
    """移植 range-bearing/loop-compatible 的 K0，水平轴改为 odom 的 x、y。

    状态为 [x, y, vx, vy]。仅在新采集帧校正。短时预测不推进后验时间。
    """

    def __init__(self):
        self.stamp_ns = None
        self.state = self.covariance = None

    def update(self, stamp_ns, origin, ray, z, sigma):
        xy = origin[:2] + z * ray[:2]
        # 旧测距以斜距给出标准差，因此用三维单位射线的水平分量。
        axis = ray[:2] / np.linalg.norm(ray)
        std = .20 if sigma is None else sigma
        noise = .01 ** 2 * np.eye(2) + std ** 2 * np.outer(axis, axis)
        if self.stamp_ns is None or stamp_ns - self.stamp_ns > 800_000_000:
            self.state = np.array([xy[0], xy[1], 0., 0.])
            self.covariance = np.diag([0., 0., .25, .25])
            self.covariance[:2, :2] = noise
        else:
            dt = (stamp_ns - self.stamp_ns) / 1e9
            if dt <= 0.:
                raise ValueError("主体观测时间未递增")
            # 连续白噪声加速度模型，沿用 K0 q=.01 和 Joseph 协方差更新。
            f = np.eye(4)
            f[0, 2] = f[1, 3] = dt
            a, b, c = .01 * dt ** 3 / 3., .01 * dt ** 2 / 2., .01 * dt
            q = np.array(((a, 0., b, 0.), (0., a, 0., b), (b, 0., c, 0.), (0., b, 0., c)))
            prior = f @ self.state
            p = f @ self.covariance @ f.T + q
            gain = np.linalg.solve(p[:2, :2] + noise, p[:2, :]).T
            self.state = prior + gain @ (xy - prior[:2])
            residual = np.eye(4)
            residual[:, :2] -= gain
            p = residual @ p @ residual.T + gain @ noise @ gain.T
            self.covariance = (p + p.T) / 2.
            speed = np.linalg.norm(self.state[2:])
            if speed > 5.:
                self.state[2:] *= 5. / speed
                for i in (2, 3):
                    self.covariance[i, i] = max(self.covariance[i, i], .25)
        self.stamp_ns = stamp_ns
        return self.state.copy()
