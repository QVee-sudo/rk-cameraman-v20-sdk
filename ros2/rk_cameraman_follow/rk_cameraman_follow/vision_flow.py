"""Opt-in, simulation-only exposure ledger and bounded handoff. No ROS dependency."""

import json
import os
from pathlib import Path
from time import monotonic_ns


TOPIC = "/experiment/visual_consumed"
OUTCOMES = ("rate", "done", "reject", "replaced")


def functional(session):
    if os.environ.get("RK_FOLLOW_LOCKSTEP", "0") == "0":
        return False
    if (os.environ.get("RK_FOLLOW_LOCKSTEP") != "1" or os.environ.get("RK_FOLLOW_FLOW_MODE") != "fix"
            or not isinstance(session, str) or len(session) != 32 or any(c not in "0123456789abcdef" for c in session)
            or os.environ.get("RK_FOLLOW_LOCKSTEP_SESSION") != session):
        raise ValueError("invalid functional simulation context")
    return True


class Flow:
    def __init__(self, part, session):
        self.session = session
        self.lockstep = functional(session)
        self.fixed = self.lockstep
        self.stream = None
        if self.lockstep:
            if not os.environ.get("RK_FOLLOW_TRACE_DIR"):
                raise ValueError("lockstep requires a trace directory")
            directory = Path(os.environ["RK_FOLLOW_TRACE_DIR"])
            directory.mkdir(parents=True, exist_ok=True)
            self.stream = (directory / ("FLOW-" + part + ".jsonl")).open(
                "x", encoding="utf-8", buffering=1
            )
            self.write("open", 0, 0, session=session, mode="fix", lockstep=self.lockstep)

    def write(self, event, stamp, sim, **extra):
        if self.stream is not None:
            entry = dict(event=event, source_sim=stamp, sim=sim, wall=monotonic_ns(), **extra)
            self.stream.write(json.dumps(entry, separators=(",", ":"), allow_nan=False) + "\n")

    def close(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None


def receipt(session, stamp, event):
    if event not in OUTCOMES or type(stamp) is not int or stamp <= 0:
        raise ValueError("invalid acknowledgement")
    return json.dumps([session, stamp, event], separators=(",", ":"))


class FrameGate:
    """One outstanding stamp. Expired, duplicate and future ACKs cannot release the next frame."""

    def __init__(self, session):
        self.session = session
        self.stamp = 0
        self.result = None
        self.pending = False

    def arm(self, stamp):
        if self.pending or type(stamp) is not int or stamp <= self.stamp:
            raise ValueError("unsettled or nonmonotonic frame")
        self.stamp = stamp
        self.result = None
        self.pending = True

    def receive(self, data):
        try:
            parts = json.loads(data)
        except (ValueError, TypeError, RecursionError):
            return False
        if not self.pending or self.result or not isinstance(parts, list) or len(parts) != 3:
            return False
        session, stamp, outcome = parts
        if (session != self.session or type(stamp) is not int or stamp != self.stamp
                or outcome not in OUTCOMES):
            return False
        self.result = outcome
        return True
