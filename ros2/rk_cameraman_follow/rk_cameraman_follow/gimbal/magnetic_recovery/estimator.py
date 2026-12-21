"""Causal horizontal search direction. No identity, camera or vehicle control."""

from collections import deque
from dataclasses import dataclass
import math


_MAX_ALIGNMENT_NS = 12_000_000_000
_SYNC_NS = 250_000_000
_FRESH_NS = 500_000_000
_BLEND_NS = 500_000_000
_MAX_NORTH_CHANGE = math.radians(15)
_HISTORY_LIMIT = 8192


def _wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


def _ns(value):
    if type(value) is not int or not 0 <= value < 2**63:
        raise ValueError("expected a nonnegative 64-bit timestamp")


def _finite(*values):
    try:
        valid = all(type(x) in (int, float) and math.isfinite(x) for x in values)
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError("expected finite numbers")


def _check_time(history, stamp):
    _ns(stamp)
    if history and stamp <= history[-1].stamp:
        raise ValueError("each stream needs increasing source timestamps")


@dataclass(frozen=True)
class _Anchor:
    stamp: int
    x: float
    y: float
    vx: float
    vy: float


@dataclass(frozen=True)
class _North:
    stamp: int
    angle: float | None
    reason: str


@dataclass(frozen=True)
class _Phone:
    stamp: int
    arrival: int
    epoch: int
    valid: bool
    east: float
    north: float
    late_step: tuple | None
    reason: str


def _latest(history, t):
    return next((row for row in reversed(history) if row.stamp <= t), None)


class MagneticRecovery:
    """One instance per session and subject, with timestamps on one timebase.

    Call robot and anchor for synchronized observations, phone for each
    MagneticPDR output (including invalid samples). Query at image exposure.
    The camera position and the visual anchor both use the same odom metres.
    """

    def __init__(self):
        self._phones = deque(maxlen=_HISTORY_LIMIT)
        self._robots = deque(maxlen=_HISTORY_LIMIT)
        self._anchors = deque(maxlen=_HISTORY_LIMIT)

    def robot(self, stamp_ns, yaw_odom_rad, heading_rad, *, reason="unknown"):
        """Heading clockwise from magnetic north, base yaw CCW in odom."""
        _check_time(self._robots, stamp_ns)
        _finite(yaw_odom_rad)
        north = None
        if heading_rad is not None:
            _finite(heading_rad)
            north = _wrap(_wrap(yaw_odom_rad) + _wrap(heading_rad))
        self._robots.append(_North(stamp_ns, north, reason))

    def end_search(self, last_search_ns):
        """Discard the old visual origin. Preserve any already queued new fixes."""
        _ns(last_search_ns)
        while self._anchors and self._anchors[0].stamp <= last_search_ns:
            self._anchors.popleft()

    def anchor(self, stamp_ns, x, y, vx=0., vy=0.):
        """Accept only a trusted, visible RGB target. Never feed back a prediction."""
        _check_time(self._anchors, stamp_ns)
        _finite(x, y, vx, vy)
        self._anchors.append(_Anchor(stamp_ns, x, y, vx, vy))

    def phone(self, sample, arrival_ns):
        """Ingest a cumulative east/north sample when delivered, never on send."""
        if not isinstance(sample, dict) or not {
            "stampNs", "epoch", "valid", "eastM", "northM"
        }.issubset(sample):
            raise ValueError("incomplete phone sample")
        stamp, epoch, valid = sample["stampNs"], sample["epoch"], sample["valid"]
        _check_time(self._phones, stamp)
        _ns(arrival_ns)
        if (arrival_ns < stamp or
                (self._phones and arrival_ns < self._phones[-1].arrival)):
            raise ValueError("inconsistent phone delivery")
        if (type(epoch) is not int or epoch < 0 or type(valid) is not bool or
                (self._phones and epoch < self._phones[-1].epoch)):
            raise ValueError("invalid phone segment")
        east, north = sample["eastM"], sample["northM"]
        _finite(east, north)
        late = sample.get("lateStep")
        if late is not None:
            if not isinstance(late, dict) or late.keys() != {"stampNs", "eastM", "northM"}:
                raise ValueError("invalid delayed stride")
            _ns(late["stampNs"])
            _finite(late["eastM"], late["northM"])
            if not valid or not late["stampNs"] < stamp:
                raise ValueError("invalid delayed stride time")
            late = (late["stampNs"], late["eastM"], late["northM"])
        self._phones.append(_Phone(stamp, arrival_ns, epoch, valid, east, north, late,
                                   sample.get("reason", "unknown")))

    def _displacement(self, start, now, audit):
        if now - start > _MAX_ALIGNMENT_NS:
            return None, "stale_alignment"
        first, current = _latest(self._robots, start), _latest(self._robots, now)
        if first is None or start - first.stamp > _SYNC_NS or first.angle is None:
            if first is not None and first.angle is None:
                audit.update(robotIssue=first.reason)
            return None, "no_robot_north_at_anchor"
        if current is None or now - current.stamp > _SYNC_NS or current.angle is None:
            if current is not None and current.angle is None:
                audit.update(robotIssue=current.reason)
            return None, "no_current_robot_north"
        change = _wrap(current.angle - first.angle)
        audit.update(northYawRad=first.angle, northChangeRad=change)
        if abs(change) > _MAX_NORTH_CHANGE + 1e-12:
            return None, "inconsistent_north"

        # Delayed packets arriving after exposure are excluded even if they are
        # already present at the time a queued frame is processed.
        last = previous = None
        late_e = late_n = 0.
        for row in reversed(self._phones):
            if row.arrival > now:
                continue
            if not row.valid or row.arrival - row.stamp > _FRESH_NS:
                audit.update(phoneIssue=row.reason if not row.valid else "delayed")
                return None, "invalid_phone_segment"
            if last is None:
                if now - row.stamp > _FRESH_NS or row.stamp <= start:
                    return None, "no_fresh_phone"
                last = row
            elif row.epoch != last.epoch or previous.stamp - row.stamp > _SYNC_NS:
                return None, "phone_discontinuity"
            if row.stamp <= start:
                if start - row.stamp > _SYNC_NS:
                    return None, "no_phone_at_anchor"
                break
            # A pair confirmed after loss can include a step already covered
            # by the visual position. Remove it once, using its own heading.
            if row.late_step and row.late_step[0] <= start:
                late_e += row.late_step[1]
                late_n += row.late_step[2]
            previous = row
        else:
            return None, "no_phone_at_anchor"

        e = last.east - row.east - late_e
        n = last.north - row.north - late_n
        c, s = math.cos(first.angle), math.sin(first.angle)
        dx, dy = n*c + e*s, n*s - e*c
        if not math.isfinite(math.hypot(dx, dy)):
            return None, "invalid_displacement"
        audit.update(packetNs=last.stamp, arrivalNs=last.arrival, phoneAnchorNs=row.stamp,
                     deltaEastM=e, deltaNorthM=n)
        return (dx, dy), "ok"

    def estimate(self, stamp_ns, camera_xyz, optical_yaw_rad):
        """Return a right-positive camera bearing, or no hint for invalid geometry."""
        _ns(stamp_ns)
        if not isinstance(camera_xyz, (tuple, list)) or len(camera_xyz) != 3:
            raise ValueError("expected camera XYZ in odom")
        _finite(*camera_xyz, optical_yaw_rad)
        result = dict(source="none", reason="no_anchor", anchorNs=None, packetNs=None,
                      arrivalNs=None, x=None, y=None, yawRad=None, bearingRad=None)
        anchor = _latest(self._anchors, stamp_ns)
        if anchor is None:
            return result
        age = stamp_ns - anchor.stamp
        result.update(anchorNs=anchor.stamp)
        if age <= 0:
            result.update(reason="anchor_age")
            return result

        # Same bounded, exponentially decaying velocity prior as the RGB arm.
        dt = -2. * math.expm1(-age / 2e9)
        scale = dt * min(1., 2. / max(1e-12, math.hypot(anchor.vx, anchor.vy)))
        dx, dy = anchor.vx * scale, anchor.vy * scale
        delta, why = self._displacement(anchor.stamp, stamp_ns, result)
        weight = 0. if delta is None else min(1., age / _BLEND_NS)
        if delta is not None:
            dx = (1. - weight) * dx + weight * delta[0]
            dy = (1. - weight) * dy + weight * delta[1]
        x, y = anchor.x + dx, anchor.y + dy
        rx, ry = x - camera_xyz[0], y - camera_xyz[1]
        distance = math.hypot(rx, ry)
        if not math.isfinite(distance) or distance < 1e-6:
            result.update(reason="undefined_direction")
            return result
        yaw = math.atan2(ry, rx)
        result.update(source="visual" if delta is None else "magnetic", reason=why,
                      blend=weight, x=x, y=y, yawRad=yaw,
                      bearingRad=_wrap(optical_yaw_rad - yaw))
        return result
