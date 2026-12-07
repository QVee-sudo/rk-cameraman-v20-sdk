"""Pitch-shaped brake and continuous release for the rated flat track."""
import math
from typing import NamedTuple

import numpy as np
from scipy.interpolate import BPoly


class BrakeTarget(NamedTuple):
    position: float
    speed: float
    pitch: float
    pitch_rate: float
    torque: float


class _PitchPlan:
    def __init__(self, coefficients, start, curve):
        self.coefficients = coefficients
        self.start = start
        self.curve = curve
        self.rate = curve.derivative()
        self.curvature = self.rate.derivative()
        self.area = curve.antiderivative()
        self.first_moment = self.area.antiderivative()
        self.elapsed = 0.
        self.duration = float(curve.x[-1])

    @property
    def finished(self):
        return self.elapsed >= self.duration-1e-10

    def sample(self, dt=0.):
        self.elapsed = min(self.duration, self.elapsed+dt)
        t = self.elapsed
        pitch, rate = float(self.curve(t)), float(self.rate(t))
        lean_acceleration, pitch_coupling, a_pitch, b_pitch = self.coefficients
        position, speed, pitch0, rate0 = self.start
        # The standing model gives v_dot = k * pitch + c * pitch_ddot.
        speed_ref = speed+lean_acceleration*float(self.area(t))+pitch_coupling*(rate-rate0)
        position_ref = (position+(speed-pitch_coupling*rate0)*t
                        +lean_acceleration*float(self.first_moment(t)) + pitch_coupling*(pitch-pitch0))
        torque = (float(self.curvature(t))-a_pitch*pitch)/b_pitch
        return BrakeTarget(position_ref, speed_ref, pitch, rate, torque)

    def release(self, duration):
        target = self.sample()
        start = [target.pitch, target.pitch_rate, float(self.curvature(self.elapsed))]
        curve = BPoly.from_derivatives([0., duration], [start, [0., 0., 0.]])
        return _PitchPlan(self.coefficients, target[:4], curve)


class AssistedBrake:
    """Provide a continuous wheel/attitude reference for a steady-speed stop."""

    handoff_s = .35

    def __init__(self, model):
        a, b = np.asarray(model["A_c"]), np.asarray(model["B_c"]).ravel()
        coupling = b[1]/b[3]
        self.coefficients = (a[1, 2]-coupling*a[3, 2], coupling, a[3, 2], b[3])
        self._plan = None
        self._releasing = False
        self._last_request = 0.

    def _profile(self, speed):
        return 6.65, .40, .60

    def _can_start(self, reference, speed, pitch, rate):
        return (abs(reference.speed) > 1. and abs(reference._last_acceleration) < 1e-8
                and speed * reference.speed > 0. and abs(pitch) <= math.radians(4.)
                and abs(rate) <= .25)

    def _stop_plan(self, position, speed, pitch, rate):
        pitch_deg, ramp, release = self._profile(speed)
        peak = -math.copysign(math.radians(pitch_deg), speed)
        return self._speed_plan((position, speed, pitch, rate), 0., peak, ramp, release)

    def _speed_plan(self, state, goal, peak, ramp, release, *, curvature=0.):
        _, speed, pitch, rate = state
        start, hold, end = [pitch, rate, curvature], [peak, 0., 0.], [0., 0., 0.]
        leading = BPoly.from_derivatives([0., ramp], [start, hold]).integrate(0., ramp)
        trailing = BPoly.from_derivatives([0., release], [hold, end]).integrate(0., release)
        gain, coupling, _, _ = self.coefficients
        plateau = ((goal-speed+coupling*rate)/gain-leading-trailing)/peak
        if plateau <= 0.:
            return None
        curve = BPoly.from_derivatives([0., ramp, ramp+plateau, ramp+plateau+release],
                                       [start, hold, hold, end])
        return _PitchPlan(self.coefficients, state, curve)

    def prepare(self, reference, request, observation, straight):
        """Handle mode changes and return a ramp anchor when yielding control."""
        interrupted = bool(request) or not straight
        anchor = None
        if self._plan is not None:
            if self._plan.finished and (interrupted or self._releasing):
                anchor = self._plan.sample()
                self._plan, self._releasing = None, False
            elif interrupted and not self._releasing:
                self._plan = self._plan.release(self.handoff_s)
                self._releasing = True
        elif straight and not request and self._last_request:
            _, speed, pitch, rate = observation
            if self._can_start(reference, speed, pitch, rate):
                self._plan = self._stop_plan(reference.position, speed, pitch, rate)
        self._last_request = request
        return anchor

    def target(self, dt):
        if self._plan is not None:
            return self._plan.sample(dt)
        return None


class LowSpeedBrake(AssistedBrake):
    """Short pitch trajectory for the validated low-speed straight approach."""

    max_speed_m_s = .26

    def _can_start(self, reference, speed, pitch, rate):
        return (.09 <= abs(speed) <= self.max_speed_m_s and abs(reference.speed) >= .08
                and abs(reference._last_acceleration) < 1e-8 and speed * reference.speed > 0.
                and abs(pitch) <= math.radians(2.) and abs(rate) <= .20)

    def _profile(self, speed):
        return .6 + 13. * abs(speed), .28, .44
