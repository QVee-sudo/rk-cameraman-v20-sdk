"""Coast from the last trusted RGB motion anchor in odom coordinates."""
from collections import deque
import math


DECAY_S = 2.0
MAX_WALK_MPS = 2.0


def _number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and abs(x) < math.inf


def _ns(t):
    return type(t) is int and 0 <= t < 2**63


def _xyz(pos):
    return isinstance(pos, (tuple, list)) and len(pos) == 3 and all(_number(a) for a in pos)


def _coast(vx, vy, t0, t1):
    """Integral of v(anchor) * exp(-age / DECAY_S). Ages in seconds."""
    scale = min(1.0, MAX_WALK_MPS / max(math.hypot(vx, vy), 1e-12))
    dt = DECAY_S * math.exp(-t0 / DECAY_S) * -math.expm1(-(t1 - t0) / DECAY_S)
    return scale * vx * dt, scale * vy * dt


class VisualEstimator:
    """One session. Recreate on reset. Inputs must already pass the ROS barrier."""

    def __init__(self):
        self._visual = deque(maxlen=64)

    def anchor(self, stamp_ns, x, y, vx, vy):
        """Accept a past RGB motion anchor in odom coordinates."""
        if (not _ns(stamp_ns) or not all(_number(u) for u in (x, y, vx, vy))
                or self._visual and stamp_ns <= self._visual[-1][0]):
            return False
        self._visual.append((stamp_ns, float(x), float(y), float(vx), float(vy)))
        return True

    def estimate(self, stamp_ns, camera_xyz):
        """Left-positive yaw from this exposure's camera centre, in odom."""
        result = dict(yawRad=None, anchorNs=None, packetNs=None, x=None, y=None,
                      reason='no-anchor', lastSeq=None, arrivalNs=None, anchorAgeS=None,
                      packetAgeS=None, usedPhone=False, alignment=None)
        if not _ns(stamp_ns) or not _xyz(camera_xyz):
            result['reason'] = 'invalid-query'
            return result
        history = [a for a in self._visual if a[0] <= stamp_ns]
        if not history:
            return result
        start, x, y, vx, vy = history[-1]
        age = (stamp_ns - start) / 1e9
        result.update(anchorNs=start, anchorAgeS=age, reason='coast')
        dx, dy = _coast(vx, vy, 0., age)
        x, y = x + dx, y + dy
        if not math.isfinite(x) or not math.isfinite(y):
            result['reason'] = 'invalid-position'
            return result
        result.update(x=x, y=y)
        dx, dy = x - camera_xyz[0], y - camera_xyz[1]
        if math.hypot(dx, dy) < 1e-6:
            result['reason'] = 'coincident'
            return result
        result['yawRad'] = math.atan2(dy, dx)
        return result
