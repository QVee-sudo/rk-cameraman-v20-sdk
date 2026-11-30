"""RK3588 HIL worker. The host owns the physics and sends only named sensor channels."""
import sys
from time import perf_counter_ns

from ..control.control_api import JOINT_NAMES, TorqueLimits
from ..control.motion import TurnLimits
from ..control.runtime import ControlRuntime, DYNAMICS
from .wire import (
    MAX_LINE, VERSION, decode, finite, fingerprint, frame_bytes, pack_observation,
    unpack_command, unpack_frame, vector,
)


class BoardRuntime(ControlRuntime):
    def _read_frame(self):
        return self._state


class Worker:
    def __init__(self):
        self.signature = fingerprint()
        self.runtime = None
        self.tick = None

    def process(self, message):
        kind = message["type"]
        if kind == "reset":
            return self._reset(message)
        if kind != "step" or self.runtime is None or message.get("session") != self.session:
            raise ValueError("HIL session must be reset before stepping")
        sequence = message["seq"]
        if type(sequence) is not int or sequence != self.sequence+1:
            raise ValueError("HIL command sequence is not consecutive")
        self.sequence = sequence
        runtime = self.runtime
        frame = unpack_frame(message["frame"], runtime.physics_hz)
        if frame.step_index != self.next_step:
            raise ValueError("HIL sensor tick is not consecutive")
        if self.tick is not None:
            runtime._state = frame
            try:
                next(self.tick)
            except StopIteration:
                self.tick = None
            else:
                raise RuntimeError("Controller yielded more than one torque command")

        observation = runtime.observation
        phase, reason, attempts = self._status()
        command = unpack_command(message["command"])
        if self.fast_gimbal and command is not None:
            command = runtime._fast_gimbal_command(command)
        # The input in this packet predates the phase in its reply. Only a later
        # neutral request can acknowledge a newly published recovery interlock.
        self.tick = runtime._control_step(command, release_neutral=self.reported_phase == "neutral")
        try:
            torque = next(self.tick)
        except StopIteration:
            self.tick, effort = None, None
            observation = runtime.observation
            phase, reason, attempts = self._status()
        else:
            effort = [finite(float(torque[name])) for name in JOINT_NAMES]
            self.next_step += runtime._substeps
        return self._reply("result", observation, phase, reason, attempts, effort)

    def _status(self):
        runtime = self.runtime
        return (runtime.recovery_phase, runtime.recovery_reason,
                runtime._recovery.attempts if runtime._recovery is not None else 0)

    def _reset(self, message):
        session = message.get("session")
        if (message.get("version") != VERSION or message.get("signature") != self.signature
                or message.get("joints") != list(JOINT_NAMES) or message.get("seq") != 0
                or not isinstance(session, str) or len(session) != 32):
            raise ValueError("HIL protocol, source, mechanical parameters, or joint order differ")
        cfg = message["config"]
        braking, recovery = cfg["braking"], cfg["recovery"]
        if (braking not in ("standard", "assisted") or recovery not in ("off", "experimental")
                or recovery == "experimental" and braking != "standard"
                or type(cfg["fast_gimbal"]) is not bool or type(cfg["timeout_ticks"]) is not int
                or cfg["timeout_ticks"] < 1):
            raise ValueError("Unsupported HIL controller configuration")
        runtime = BoardRuntime()
        runtime._configure_control("flat", "sensor", .5, braking, recovery)
        if (cfg["control_hz"], cfg["physics_hz"]) != (runtime.control_hz, runtime.physics_hz):
            raise ValueError("HIL control and physics rates differ")
        allowed = set().union(*runtime.profile["world_profiles"].values())
        drive = cfg["drive"]
        if (not isinstance(drive, dict) or set(drive)-allowed
                or not {"speed_limit", "acceleration_limit"} <= drive.keys()):
            raise ValueError("Unrecognized HIL drive profile")
        runtime._drive = {key: finite(value) for key, value in drive.items()}
        runtime._timeout_ticks = cfg["timeout_ticks"]
        runtime._turn_limits = None if cfg["turn"] is None else TurnLimits(*vector(cfg["turn"], 4))
        runtime._torque_caps = TorqueLimits.load(DYNAMICS).torque_caps
        runtime._state = unpack_frame(message["frame"], runtime.physics_hz)
        observation = runtime._reset_control()
        # Preserve the effective supervisor setting even for the deliberately early acceptance fixture.
        runtime._drive["speed_limit"] = finite(cfg["recovery_speed_profile"])
        self.runtime, self.tick = runtime, None
        self.next_step = runtime._state.step_index
        self.fast_gimbal = cfg["fast_gimbal"]
        self.session, self.sequence = session, 0
        return self._reply("ready", observation, *self._status(), None)

    def _reply(self, kind, obs, phase, reason, attempts, effort):
        self.reported_phase = phase
        return dict(type=kind, session=self.session, seq=self.sequence, obs=pack_observation(obs),
                    phase=phase, reason=reason, attempts=attempts, torque=effort)


def main():
    worker = Worker()
    while line := sys.stdin.buffer.readline(MAX_LINE+1):
        try:
            start = perf_counter_ns()
            reply = worker.process(decode(line))
            reply["compute_ns"] = perf_counter_ns()-start
            sys.stdout.buffer.write(frame_bytes(reply))
            sys.stdout.buffer.flush()
        except (ValueError, TypeError, KeyError, ArithmeticError, RuntimeError) as error:
            sys.stdout.buffer.write(frame_bytes(dict(type="error", reason=str(error)[:250])))
            sys.stdout.buffer.flush()
            return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
