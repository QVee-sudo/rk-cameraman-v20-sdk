"""Automatic stopping policy for the rated track and board HIL."""

from rk_cameraman_sim.control.braking import AssistedBrake, LowSpeedBrake


class TrackBrake(LowSpeedBrake):
    """Choose a pitch trajectory from the measured signed axle speed."""

    handoff_s = .90

    def _can_start(self, reference, speed, pitch, rate):
        if abs(speed) <= self.max_speed_m_s:
            return super()._can_start(reference, speed, pitch, rate)
        return AssistedBrake._can_start(self, reference, speed, pitch, rate)

    def _profile(self, speed):
        if abs(speed) <= self.max_speed_m_s:
            return super()._profile(speed)
        if speed < 0.:
            # The reverse load transfer reaches the hip guard sooner.
            return min(14., 6. + 3. * abs(speed)), .75, .65
        approach = min(1., max(0., (speed - 2.2) / .8))
        rated = min(1., max(0., (speed - 3.) / .6))
        # Extra build-up time near rated speed leaves room for the brief
        # forward wheel motion needed to establish the braking lean.
        return 18. + 2. * approach, .42 + .10 * approach + .10 * rated, .65 + .07 * approach
