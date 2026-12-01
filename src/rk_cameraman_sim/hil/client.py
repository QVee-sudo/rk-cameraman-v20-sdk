"""Host-side pairing of each HIL exchange with a MuJoCo control tick."""
from collections import deque
from dataclasses import astuple, replace
import math
import subprocess
import time
from uuid import uuid4

from ..control.control_api import JOINT_NAMES, SimulationFault
from .transport import ADB as ADB, Link, adb_device as adb_device
from .wire import PHASES, VERSION, finite, fingerprint, pack_command, pack_frame, unpack_observation, vector


class HIL:
    def __init__(self, endpoint, clock, *, fast_gimbal=False, recovery_enabled=False):
        if clock not in ("lockstep", "realtime"):
            raise ValueError("hil_clock must be 'lockstep' or 'realtime'")
        self.link = Link(endpoint)
        self.clock = clock
        self.signature = fingerprint()
        self.fast_gimbal = fast_gimbal
        self.recovery_enabled = recovery_enabled
        self.fault = None
        self.reset()

    def reset(self):
        if self.fault is not None:
            self.link.close_worker()
        self.pending_reset = True
        self.phase = "drive" if self.recovery_enabled else "off"
        self.reason = None
        self.attempts = 0
        self.fault = None
        self.stop_requested = None
        self.sequence = 0
        self.ticks = 0
        self.timing = deque(maxlen=100_000)
        self.base_ns = None

    def _accept(self, reply, expected, sim, frame):
        phase, reason, attempts = reply["phase"], reply["reason"], reply["attempts"]
        if (reply.get("type") != expected or phase not in PHASES or (reason is not None and not isinstance(reason, str))
                or type(attempts) is not int or attempts < 0 or attempts > 2):
            raise ValueError("HIL response status is invalid")
        observation = unpack_observation(reply["obs"], frame, sim._state.guards, sim.physics_hz)
        self.phase, self.reason, self.attempts = phase, reason, attempts
        sim._observation = observation

    def _start(self, sim, frame):
        self.link.open()
        self.session = uuid4().hex
        self.recovery_enabled = sim._recovery is not None
        # The applied reference profile and the supervisor's early threshold are distinct
        # in the historical high-speed early-handoff acceptance fixture.
        cfg = dict(control_hz=sim.control_hz, physics_hz=sim.physics_hz, braking=sim.braking,
                   recovery="experimental" if self.recovery_enabled else "off",
                   drive={key: getattr(sim._controller.ref, key) for key in sim._drive},
                   recovery_speed_profile=sim._drive["speed_limit"], timeout_ticks=sim._timeout_ticks,
                   turn=None if sim._turn_limits is None else astuple(sim._turn_limits), fast_gimbal=self.fast_gimbal)
        reply = self.link.exchange(dict(type="reset", session=self.session, seq=0, version=VERSION,
                                        signature=self.signature, joints=JOINT_NAMES, config=cfg,
                                        frame=pack_frame(frame, sim._state.guards)), time.perf_counter_ns()+5_000_000_000)
        self._accept(reply, "ready", sim, frame)
        if reply["torque"] is not None:
            raise ValueError("HIL worker returned torque during reset")
        self.pending_reset = False

    def _schedule(self, hz):
        start = time.perf_counter_ns()
        if self.clock == "lockstep":
            return start, start+1_000_000_000, None
        if self.base_ns is None:
            self.base_ns = start
        target = self.base_ns+self.ticks*1_000_000_000//hz
        end = self.base_ns+(self.ticks+1)*1_000_000_000//hz
        # The headless clock uses absolute releases rather than accumulating sleep jitter.
        if target-start > 300_000:
            time.sleep((target-start-300_000)/1e9)
        while time.perf_counter_ns() < target:
            pass
        return target, target+6_000_000, end

    def step(self, sim, command):
        if self.fault is not None or self.phase == "paused":
            return sim.observation
        try:
            self._step(sim, command)
        except (OSError, ValueError, KeyError, TypeError, ArithmeticError, RecursionError,
                SimulationFault, subprocess.SubprocessError) as error:
            self.fault = self.reason = str(error)
            self.phase = "paused"
            sim._clear_torque()
            sim._observation = replace(sim.observation, odometry_valid=False)
            self.link.close_worker()
        return sim.observation

    def _step(self, sim, command):
        frame = sim._read_frame()
        if self.pending_reset:
            self._start(sim, frame)
        if self.stop_requested is not None and command is None:
            command = self.stop_requested
        self.stop_requested = None
        self.sequence += 1

        target, reply_deadline, tick_deadline = self._schedule(sim.control_hz)
        start = time.perf_counter_ns()
        reply = self.link.exchange(dict(type="step", session=self.session, seq=self.sequence,
                                        frame=pack_frame(frame, sim._state.guards),
                                        command=pack_command(command)), reply_deadline)
        received = time.perf_counter_ns()
        self._accept(reply, "result", sim, frame)
        compute_ns = finite(reply["compute_ns"])
        if compute_ns < 0:
            raise ValueError("Invalid board compute duration")
        if tick_deadline is not None and time.perf_counter_ns() >= tick_deadline:
            raise TimeoutError("HIL physics deadline expired before torque could be applied")

        torque = reply["torque"]
        if torque is None:
            if self.phase != "paused":
                raise ValueError("HIL worker withheld effort outside the paused phase")
            sim._clear_torque()
            return
        if self.phase == "paused":
            raise ValueError("HIL worker returned torque while paused")
        sim._apply_hil_torque(dict(zip(JOINT_NAMES, vector(torque, 6))))
        finished = time.perf_counter_ns()
        self.timing.append(((received-start)/1e6, compute_ns/1e6, (finished-target)/1e6, (finished-received)/1e6))
        self.ticks += 1
        if tick_deadline is not None and finished > tick_deadline:
            raise TimeoutError("HIL physics tick exceeded the 120 Hz period")

    def summary(self):
        def stats(values):
            ordered = sorted(values)
            return ({f"p{int(q*100)}": ordered[math.ceil(q*len(ordered))-1] for q in (.50, .95, .99, 1.)}
                    if ordered else {})

        keys = ("exchange_ms", "board_compute_ms", "end_to_end_ms", "host_apply_ms")
        return dict(clock=self.clock, ticks=self.ticks, fault=self.fault,
                    timing={key: stats(values) for key, values in zip(keys, zip(*self.timing))})

    def close(self):
        self.link.close()
