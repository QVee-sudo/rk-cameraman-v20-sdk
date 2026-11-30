"""One bounded sensor-to-torque exchange per local MuJoCo control tick."""
from collections import deque
from dataclasses import astuple, replace
import math
import os
import select
import subprocess
import sys
import time
from urllib.parse import urlsplit
from uuid import uuid4

from ..control.control_api import JOINT_NAMES, SimulationFault
from .wire import (
    MAX_LINE, PHASES, VERSION, decode, finite, fingerprint, frame_bytes, pack_command,
    pack_frame, unpack_observation, vector,
)

BUNDLE = "/data/local/tmp/rk-v20-hil/current"
WORKER = "rk_cameraman_sim.hil.worker"
ADB = ("adb", "-H", "127.0.0.1", "-P", "5037")


def adb_device(endpoint):
    url = urlsplit(endpoint)
    if (url.scheme != "adb" or url.username or not url.hostname or url.path or url.query or url.fragment
            or not url.port or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-" for c in url.hostname)):
        raise ValueError("Use --hil adb://HOST:PORT or --hil loopback")
    return f"{url.hostname}:{url.port}"


class Link:
    def __init__(self, endpoint):
        self.device = None if endpoint == "loopback" else adb_device(endpoint)
        self.connected_here = False
        self.child = None
        self.buffer = b""

    def open(self):
        if self.child is not None:
            return
        if self.device is None:
            command = [sys.executable, "-B", "-u", "-m", WORKER]
        else:
            state = subprocess.run((*ADB, "-s", self.device, "get-state"), capture_output=True, text=True, timeout=5)
            if state.stdout.strip() != "device":
                reply = subprocess.run((*ADB, "connect", self.device), capture_output=True, text=True, timeout=8)
                self.connected_here = reply.stdout.startswith(f"connected to {self.device}")
                if not self.connected_here and not reply.stdout.startswith(f"already connected to {self.device}"):
                    raise ConnectionError(f"ADB could not connect to {self.device}: {reply.stdout.strip() or reply.stderr.strip()}")
            remote = (f"cd {BUNDLE} && exec env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "
                      f"PYTHONPATH={BUNDLE}/src:{BUNDLE}/site python3 -B -u -m {WORKER}")
            cpu = os.environ.get("RK_V20_HIL_CPU")
            if cpu is not None:
                if not cpu.isascii() or not cpu.isdecimal():
                    raise ValueError("RK_V20_HIL_CPU must be one numeric board CPU index")
                remote = remote.replace("exec env", f"exec taskset -c {cpu} env", 1)
            command = [*ADB, "-s", self.device, "shell", "-T", remote]
        self.child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self.buffer = b""
        os.set_blocking(self.child.stdin.fileno(), False)
        os.set_blocking(self.child.stdout.fileno(), False)

    @staticmethod
    def _remaining(deadline):
        remaining = (deadline-time.perf_counter_ns())/1e9
        if remaining <= 0.:
            raise TimeoutError("HIL reply deadline exceeded")
        return remaining

    def exchange(self, request, deadline):
        child = self.child
        if child is None:
            raise ConnectionError("HIL worker is disconnected")
        payload = frame_bytes(request)
        sent = 0
        while sent < len(payload):
            if not select.select([], [child.stdin], [], self._remaining(deadline))[1]:
                raise TimeoutError("HIL request could not be written before deadline")
            sent += os.write(child.stdin.fileno(), payload[sent:])
        while b"\n" not in self.buffer:
            if len(self.buffer) >= MAX_LINE:
                raise ValueError("HIL response exceeds frame size")
            if not select.select([child.stdout], [], [], self._remaining(deadline))[0]:
                raise TimeoutError("HIL reply deadline exceeded")
            chunk = os.read(child.stdout.fileno(), MAX_LINE)
            if not chunk:
                raise ConnectionError("HIL worker closed its stream")
            self.buffer += chunk
        self._remaining(deadline)
        line, self.buffer = self.buffer.split(b"\n", 1)
        reply = decode(line+b"\n")
        if reply.get("type") == "error":
            raise ValueError(f"HIL worker rejected the request: {reply.get('reason', '')}")
        if reply.get("session") != request["session"] or reply.get("seq") != request["seq"]:
            raise ValueError("HIL response session or sequence mismatch")
        return reply

    def close_worker(self):
        if self.child is not None:
            child, self.child = self.child, None
            child.stdin.close()
            try:
                child.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            child.stdout.close()

    def close(self):
        self.close_worker()
        if self.connected_here:
            self.connected_here = False
            try:
                subprocess.run((*ADB, "disconnect", self.device), capture_output=True, timeout=4)
            except (OSError, subprocess.SubprocessError):
                pass


class HIL:
    def __init__(self, endpoint, clock):
        if clock not in ("lockstep", "realtime"):
            raise ValueError("hil_clock must be 'lockstep' or 'realtime'")
        self.link = Link(endpoint)
        self.clock = clock
        self.fast_gimbal = False
        self.signature = fingerprint()
        self.recovery_enabled = False
        self.reset()

    def reset(self):
        if getattr(self, "fault", None) is not None:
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
            frame = sim._read_frame()
            if self.pending_reset:
                self._start(sim, frame)
            if self.stop_requested is not None and command is None:
                command = self.stop_requested
            self.stop_requested = None
            self.sequence += 1
            target, deadline, end = self._schedule(sim.control_hz)
            start = time.perf_counter_ns()
            reply = self.link.exchange(dict(type="step", session=self.session, seq=self.sequence,
                                            frame=pack_frame(frame, sim._state.guards),
                                            command=pack_command(command)), deadline)
            received = time.perf_counter_ns()
            self._accept(reply, "result", sim, frame)
            computed = finite(reply["compute_ns"])
            if computed < 0:
                raise ValueError("Invalid board compute duration")
            if end is not None and time.perf_counter_ns() >= end:
                raise TimeoutError("HIL physics deadline expired before torque could be applied")
            if reply["torque"] is None:
                if self.phase != "paused":
                    raise ValueError("HIL worker withheld effort outside the paused phase")
                sim._backend.data.ctrl.fill(0.)
                return sim.observation
            if self.phase == "paused":
                raise ValueError("HIL worker returned torque while paused")
            sim._apply_torque(dict(zip(JOINT_NAMES, vector(reply["torque"], 6))))
            sim._cycle += 1
            now = time.perf_counter_ns()
            self.timing.append(((received-start)/1e6, computed/1e6, (now-target)/1e6, (now-received)/1e6))
            self.ticks += 1
            if end is not None and now > end:
                raise TimeoutError("HIL physics tick exceeded the 120 Hz period")
        except (OSError, ValueError, KeyError, TypeError, ArithmeticError, RecursionError,
                SimulationFault, subprocess.SubprocessError) as error:
            self.fault = self.reason = str(error)
            self.phase = "paused"
            sim._backend.data.ctrl.fill(0.)
            sim._observation = replace(sim.observation, odometry_valid=False)
            self.link.close_worker()
        return sim.observation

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
