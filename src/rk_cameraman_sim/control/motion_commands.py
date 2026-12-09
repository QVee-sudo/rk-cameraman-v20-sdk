"""按控制会话的时钟校验指令，并在多个停车来源之间保留联锁。"""

from dataclasses import replace

from ..types import MotionCommand


class MotionCommands:
    def __init__(self, timeout_s):
        self.timeout_s = timeout_s
        self.command = MotionCommand()
        self.expires_s = timeout_s
        self.stamps = {}
        self.stops = {}

    def stop(self, now):
        self.command = replace(self.command, speed_m_s=0., yaw_rate_rad_s=0., safety_stop=None)
        self.expires_s = now+self.timeout_s

    def update(self, command, now):
        accepted = False
        if command is not None:
            stamp = command.stamp_s
            sequence = command.sequence if command.sequence is not None else -1
            if stamp is None or (
                (stamp, sequence) > self.stamps.get(command.source, (-1., -1))
                and now-self.timeout_s < stamp <= now+1e-9
            ):
                accepted = True
                if stamp is not None:
                    self.stamps[command.source] = stamp, sequence
                stop = command.safety_stop
                if stop is not None:
                    if stop.active:
                        self.stops[command.source] = stop, stamp, command.sequence
                    elif command.valid:
                        self.stops.pop(command.source, None)
                self.command = command if command.valid else replace(command, speed_m_s=0., yaw_rate_rad_s=0.)
                self.expires_s = (now if stamp is None else stamp)+self.timeout_s
        if now+1e-9 >= self.expires_s and self.command.valid:
            self.command = replace(self.command, speed_m_s=0., yaw_rate_rad_s=0., valid=False, safety_stop=None)
        effective = self.command
        if self.stops:
            owner = max(self.stops, key=lambda source: self.stops[source][0].rapid)
            stop, stamp, sequence = self.stops[owner]
            effective = replace(effective, speed_m_s=0., yaw_rate_rad_s=0.,
                                source=owner, stamp_s=stamp, sequence=sequence, safety_stop=stop)
        return effective, accepted
