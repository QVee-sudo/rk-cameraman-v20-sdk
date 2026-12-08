"""开阔地验收人物，由独立遥控话题按仿真时钟推进。"""

import math
from time import monotonic

from rk_cameraman_sim.worlds import Person


class ManualPerson(Person):
    max_speed_m_s = 2.0
    command_timeout_s = .30

    def __init__(self, model, data):
        super().__init__(model, data)
        ground = model.geom("ground")
        self.floor = tuple(zip(ground.pos[:2], ground.size[:2] - model.geom_size[self.capsule, 0]))
        self._reset()

    def _reset(self):
        self.x, self.y, self.yaw = 2.85, 0., 0.
        self.last_step_s = self.gait_s = 0.
        self.velocity = (0., 0.)
        self.last_command = -math.inf

    def receive(self, msg):
        x, y = msg.linear.x, msg.linear.y
        speed = math.hypot(x, y)
        if math.isfinite(speed) and speed > 0.:
            scale = min(1., self.max_speed_m_s/speed)
            self.velocity = (x*scale, y*scale)
        else:
            self.velocity = (0., 0.)
        self.last_command = monotonic()

    def update(self, time_s):
        if time_s < self.last_step_s:
            self._reset()
        dt = time_s-self.last_step_s
        self.last_step_s = time_s
        if monotonic()-self.last_command >= self.command_timeout_s:
            self.velocity = (0., 0.)
        x, y = (min(center+half, max(center-half, pos+dt*speed))
                for (center, half), pos, speed in zip(self.floor, (self.x, self.y), self.velocity))
        dx, dy = x-self.x, y-self.y
        self.x, self.y = x, y
        if dx or dy:
            self.yaw = math.atan2(dy, dx)
            self.gait_s += dt
        else:
            self.gait_s = 0.
        self._apply_pose(x, y, self.yaw, self.gait_s)
