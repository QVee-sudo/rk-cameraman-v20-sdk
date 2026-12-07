"""额定赛道和板端硬件在环使用的自动停车策略。"""

from rk_cameraman_sim.control.braking import AssistedBrake, LowSpeedBrake


class TrackBrake(LowSpeedBrake):
    """根据带方向的轮轴实测速度选择俯仰轨迹。"""

    handoff_s = .90

    def _can_start(self, reference, speed, pitch, rate):
        if abs(speed) <= self.max_speed_m_s:
            return super()._can_start(reference, speed, pitch, rate)
        return AssistedBrake._can_start(self, reference, speed, pitch, rate)

    def _profile(self, speed):
        if abs(speed) <= self.max_speed_m_s:
            return super()._profile(speed)
        if speed < 0.:
            # 倒车制动时的载荷转移会更早触发髋关节保护。
            return min(14., 6. + 3. * abs(speed)), .75, .65
        approach = min(1., max(0., (speed - 2.2) / .8))
        rated = min(1., max(0., (speed - 3.) / .6))
        # 接近额定速度时延长制动建立时间，为机身形成制动倾角所需的
        # 短暂车轮前滚留出余量。
        return 18. + 2. * approach, .42 + .10 * approach + .10 * rated, .65 + .07 * approach
