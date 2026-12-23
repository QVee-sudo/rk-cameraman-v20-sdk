"""Magnetic north heading and causal pedestrian displacement, in metres.

One update takes a synchronized sample in a single right-handed body frame.
For the phone, +X is right, +Y points out the top and +Z out of the display.
For a robot with forward/left/up axes, pass forward=(1, 0, 0). The caller
must correct sensor mounting and hard/soft iron before supplying samples.
"""

import math


_MAX_GAP_NS = 500_000_000
_CORRECTION_S = 0.50
_MAX_INNOVATION = math.radians(35)
_MIN_STEP_NS = 300_000_000
_MAX_STEP_NS = 950_000_000
_STEP_M = 0.68


def _triple(values):
    """Return a finite vector, rejecting booleans and numeric strings."""
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        return None
    if any(type(v) not in (int, float) for v in values):
        return None
    try:
        vector = tuple(map(float, values))
    except OverflowError:
        return None
    return vector if math.isfinite(math.hypot(*vector)) else None


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _unit(vector, minimum=1e-6):
    if vector is None:
        return None
    norm = math.hypot(*vector)
    if norm < minimum:
        return None
    return tuple(v / norm for v in vector)


def _horizontal(vector, up, minimum):
    z = _dot(vector, up)
    return _unit(tuple(v - z * u for v, u in zip(vector, up)), minimum)


def _rotate(vector, axis, angle):
    """Rodrigues rotation about a unit axis."""
    c, s = math.cos(angle), math.sin(angle)
    along = (1 - c) * _dot(axis, vector)
    return tuple(c * v + s * w + along * u
                 for v, w, u in zip(vector, _cross(axis, vector), axis))


def _wrap(angle):
    angle = math.remainder(angle, math.tau)
    return -math.pi if angle == math.pi else angle


def _heading(forward, north, up):
    east = _cross(north, up)
    return _wrap(math.atan2(_dot(forward, east), _dot(forward, north)))


class Compass:
    """Clockwise radians from local magnetic north, in [-pi, pi).

    up points upward and may be a unit vector or the Android gravity vector.
    A gap over 500 ms ends the attitude solution. The gap sample is invalid
    and the next usable sample starts from magnetic north. A rejected heading
    innovation never seeds a new heading by itself.
    """

    def __init__(self, forward=(0, 1, 0)):
        self._forward = _unit(_triple(forward))
        if self._forward is None:
            raise ValueError("forward must be a finite nonzero body vector")
        self._stamp_ns = self._north = self._rate = None
        self.reason = "uninitialized"

    def _reject(self, reason):
        self.reason = reason
        self._north = None
        return None

    def update(self, stamp_ns, up, magnetic_ut, gyro_rad_s, *, calibrated=True):
        """Accept body-frame magnetic field in µT and right-handed gyro in rad/s."""
        if type(stamp_ns) is not int or not 0 <= stamp_ns < 2**63:
            self.reason = "invalid_stamp"
            return None
        previous = self._stamp_ns
        if previous is not None and stamp_ns <= previous:
            self.reason = "non_monotonic"
            return None
        self._stamp_ns = stamp_ns
        if previous is not None and stamp_ns - previous > _MAX_GAP_NS:
            return self._reject("gap")
        if calibrated is not True:
            return self._reject("uncalibrated")
        up = _unit(_triple(up))
        if up is None:
            return self._reject("invalid_up")
        forward = _horizontal(self._forward, up, 0.25)
        if forward is None:
            return self._reject("vertical_forward")
        rate = _triple(gyro_rad_s)
        if rate is None or math.hypot(*rate) > 20:
            return self._reject("invalid_gyro")
        field = _triple(magnetic_ut)
        if field is None or not 20 <= math.hypot(*field) <= 70:
            return self._reject("invalid_field")
        north = _horizontal(field, up, 8)
        if north is None:
            return self._reject("weak_horizontal_field")
        heading = _heading(forward, north, up)
        if self._north is not None:
            dt = (stamp_ns - previous) * 1e-9
            # World north expressed in the rotating body frame undergoes
            # the inverse of the body's full 3D angular displacement.
            mean = tuple((a + b) * 0.5 for a, b in zip(self._rate, rate))
            speed = math.hypot(*mean)
            predicted = self._north
            if speed > 1e-12:
                axis = tuple(v / speed for v in mean)
                predicted = _rotate(predicted, axis, -speed * dt)
            predicted = _horizontal(predicted, up, 0.25)
            if predicted is None:
                return self._reject("inconsistent_tilt")
            gyro_heading = _heading(forward, predicted, up)
            innovation = _wrap(heading - gyro_heading)
            if abs(innovation) > _MAX_INNOVATION + 1e-12:
                # Keep predicting for the next gate only. Never report this
                # uncorrected value or reinitialize from a disturbed field.
                self._north, self._rate = predicted, rate
                self.reason = "innovation"
                return None
            gain = -math.expm1(-dt / _CORRECTION_S)
            heading = _wrap(gyro_heading + gain * innovation)
            north = _rotate(predicted, up, gain * innovation)
        self._north, self._rate = north, rate
        self.reason = "ok"
        return heading


class MagneticPDR:
    """Phone stride estimate relative to the first valid sample in each epoch.

    A valid heading is available even at rest. The phone top must point along
    the direction of travel. Invalid rows hold the previous endpoint. On
    recovery, coordinates and step count restart in a new epoch.
    """

    def __init__(self):
        self._compass = Compass()
        self._epoch = 0
        self._active = self._had_segment = False
        self._reset_motion()

    def _reset_motion(self):
        self._east = self._north = 0.0
        self._steps = 0
        self._acc_stamp = self._pulse_stamp = self._pulse_heading = None
        self._smooth = self._baseline = 0.0
        self._armed, self._confirmed = True, False

    def _advance(self, heading):
        east, north = _STEP_M * math.sin(heading), _STEP_M * math.cos(heading)
        self._steps += 1
        self._east += east
        self._north += north
        return east, north

    def _pulse(self, stamp_ns, heading):
        late = None
        dt = None if self._pulse_stamp is None else stamp_ns - self._pulse_stamp
        if dt is not None and dt < _MIN_STEP_NS:
            return
        if dt is None or dt > _MAX_STEP_NS:
            self._confirmed = False
        else:
            if not self._confirmed:
                east, north = self._advance(self._pulse_heading)
                late = dict(stampNs=self._pulse_stamp, eastM=east, northM=north)
            self._advance(heading)
            self._confirmed = True
        self._pulse_stamp, self._pulse_heading = stamp_ns, heading
        return late

    def _count(self, stamp_ns, vertical, heading):
        # P81 A step detector, driven by the actual IMU sample intervals.
        previous, self._acc_stamp = self._acc_stamp, stamp_ns
        if previous is None:
            return
        dt = (stamp_ns - previous) * 1e-9
        self._smooth += -math.expm1(-dt / 0.050) * (vertical - self._smooth)
        self._baseline += -math.expm1(-dt / 0.40) * (self._smooth - self._baseline)
        signal = self._smooth - self._baseline
        if signal <= -0.30:
            self._armed = True
        if self._armed and signal >= 0.60:
            self._armed = False
            return self._pulse(stamp_ns, heading)
        return None

    def update(self, stamp_ns, up, magnetic_ut, gyro_rad_s, linear_accel, *, calibrated=True):
        """Consume gravity-removed body accelerations in m/s² at source time.

        lateStep identifies the first step of a newly confirmed pair. Both
        steps are already included in the cumulative displacement on this
        sample. Discard the delayed increment when differencing against an
        anchor obtained at or after its original pulse.
        """
        heading = self._compass.update(stamp_ns, up, magnetic_ut, gyro_rad_s,
                                       calibrated=calibrated)
        reason = self._compass.reason
        if heading is not None:
            accel = _triple(linear_accel)
            if accel is None:
                heading, reason = None, "invalid_accel"
        late = None
        if heading is None:
            self._active = False
        else:
            if not self._active:
                if self._had_segment:
                    self._epoch += 1
                self._reset_motion()
                self._had_segment = self._active = True
            late = self._count(stamp_ns, _dot(accel, _unit(_triple(up))), heading)
        return dict(eastM=self._east, northM=self._north, headingRad=heading,
                    steps=self._steps, epoch=self._epoch, valid=self._active,
                    reason=reason, stampNs=stamp_ns, lateStep=late)
