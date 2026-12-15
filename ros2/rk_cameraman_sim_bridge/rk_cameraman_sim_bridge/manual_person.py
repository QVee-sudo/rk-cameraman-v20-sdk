"""遥控验收人物，由仿真时钟推进移动、朝向和步态。"""

import math
from time import monotonic

import mujoco

from rk_cameraman_sim.worlds import Person, ROOM_GROUP


class ManualPerson(Person):
    max_speed_m_s = 3.5
    command_timeout_s = .30
    acceleration_m_s2 = 2.2
    deceleration_m_s2 = 3.2
    turn_rate_rad_s = 2.5
    nominal_gait_speed_m_s = .95

    def __init__(self, model, data, *, start_xy=(2.85, 0.)):
        super().__init__(model, data)
        self.start_xy = tuple(start_xy)
        radius = model.geom_size[self.capsule, 0]
        ground = model.geom("ground")
        self.floor = tuple(zip(ground.pos[:2], ground.size[:2] - radius))
        # 只投影与人物胶囊有高度交叠的物体。高处树冠、屋檐不能封住脚下通道。
        capsule_top = (model.body("follow_person").pos[2] + model.geom_pos[self.capsule, 2]
                       + model.geom_size[self.capsule, 1] + radius)
        self.obstacles = []
        for index in range(model.ngeom):
            if (model.geom_group[index] != ROOM_GROUP or model.geom_bodyid[index] != 0
                    or model.geom_type[index] != mujoco.mjtGeom.mjGEOM_BOX
                    or not (model.geom_contype[index] or model.geom_conaffinity[index])):
                continue
            if model.geom_pos[index, 2] - model.geom_size[index, 2] >= capsule_top:
                continue
            x, y = model.geom_pos[index, :2]
            half_x, half_y = model.geom_size[index, :2] + radius
            w, qx, qy, qz = model.geom_quat[index]
            yaw = math.atan2(2*(w*qz + qx*qy), 1 - 2*(qy*qy + qz*qz))
            self.obstacles.append((x, y, math.cos(yaw), math.sin(yaw), half_x, half_y))
        self._reset()

    def _reset(self):
        self.x, self.y = self.start_xy
        self.yaw = 0.
        self.last_step_s = self.gait_s = 0.
        self.velocity = self.target_velocity = (0., 0.)
        self.last_command = -math.inf

    def receive(self, msg):
        x, y = msg.linear.x, msg.linear.y
        speed = math.hypot(x, y)
        scale = min(1., self.max_speed_m_s/speed) if math.isfinite(speed) and speed > 0. else 0.
        self.target_velocity = (x*scale, y*scale) if scale else (0., 0.)
        self.last_command = monotonic()

    @property
    def command_velocity(self):
        return self.target_velocity if monotonic()-self.last_command < self.command_timeout_s else (0., 0.)

    def _blocked(self, start, end):
        # 将位移段变换到盒的局部平面。用胶囊半径扩大边界，保留墙角净空。
        dx, dy = end[0]-start[0], end[1]-start[1]
        for x, y, c, s, half_x, half_y in self.obstacles:
            sx, sy = start[0]-x, start[1]-y
            enter, leave = 0., 1.
            for pos, delta, half in ((c*sx+s*sy, c*dx+s*dy, half_x),
                                     (-s*sx+c*sy, -s*dx+c*dy, half_y)):
                if abs(delta) < 1e-12:
                    if abs(pos) >= half:
                        break
                    continue
                low, high = sorted(((-half-pos)/delta, (half-pos)/delta))
                enter, leave = max(enter, low), min(leave, high)
                if enter >= leave:
                    break
            else:
                return True
        return False

    def update(self, time_s):
        if time_s < self.last_step_s:
            self._reset()
        dt = time_s-self.last_step_s
        self.last_step_s = time_s
        if not dt:
            self._apply_pose(self.x, self.y, self.yaw, self.gait_s)
            return
        target = self.command_velocity
        vx, vy = self.velocity
        dx, dy = target[0]-vx, target[1]-vy
        change = math.hypot(dx, dy)
        decelerating = math.hypot(*target) < math.hypot(vx, vy)
        rate = self.deceleration_m_s2 if decelerating else self.acceleration_m_s2
        if change > rate*dt:
            fraction = rate*dt/change
            vx, vy = vx+dx*fraction, vy+dy*fraction
        else:
            vx, vy = target
        desired = self.x+vx*dt, self.y+vy*dt
        x, y = (min(center+half, max(center-half, pos+dt*speed))
                for (center, half), pos, speed in zip(self.floor, (self.x, self.y), (vx, vy)))
        if self._blocked((self.x, self.y), (x, y)):
            # 无法走直线时分别尝试两轴，仍可沿墙移动。
            if self._blocked((self.x, self.y), (x, self.y)):
                x = self.x
            if self._blocked((x, self.y), (x, y)):
                y = self.y
        dx, dy = x-self.x, y-self.y
        self.x, self.y = x, y
        self.velocity = (vx, vy) if (x, y) == desired else (dx/dt, dy/dt)
        distance = math.hypot(dx, dy)
        if distance > .05*dt:
            error = math.remainder(math.atan2(dy, dx)-self.yaw, math.tau)
            turn = min(self.turn_rate_rad_s*dt, max(-self.turn_rate_rad_s*dt, error))
            self.yaw = math.remainder(self.yaw+turn, math.tau)
        # 实际走近的距离决定步频。减速时动画同步放慢，停住时保留相位。
        self.gait_s += distance/self.nominal_gait_speed_m_s
        self._apply_pose(x, y, self.yaw, self.gait_s)
