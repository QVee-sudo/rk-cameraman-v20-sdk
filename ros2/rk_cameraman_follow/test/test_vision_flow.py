"""Functional exposures cannot be enabled by a stale QoS or trace setting."""

import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from rk_cameraman_follow.vision_flow import Flow, FrameGate, receipt


SESSION = "0a" * 16
ENABLED = {"RK_FOLLOW_LOCKSTEP": "1", "RK_FOLLOW_LOCKSTEP_SESSION": SESSION, "RK_FOLLOW_FLOW_MODE": "fix"}


class VisionFlowTest(TestCase):
    def test_normal_does_not_change_qos_or_create_logs(self):
        with TemporaryDirectory() as tmp:
            for settings in ({}, {"RK_FOLLOW_FLOW_MODE": "fix", "RK_FOLLOW_TRACE_DIR": tmp},
                             {**ENABLED, "RK_FOLLOW_LOCKSTEP": "0", "RK_FOLLOW_TRACE_DIR": tmp}):
                with patch.dict(os.environ, settings, clear=True):
                    flow = Flow("BRIDGE", "ordinary")
                    self.assertFalse(flow.lockstep)
                    self.assertFalse(flow.fixed)
                    flow.write("valid", 1, 1)
                    flow.close()
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_partial_or_wrong_context_cannot_enable(self):
        with TemporaryDirectory() as tmp:
            for change in ({"RK_FOLLOW_LOCKSTEP": "yes"}, {"RK_FOLLOW_FLOW_MODE": "off"},
                           {"RK_FOLLOW_LOCKSTEP_SESSION": "9" * 32}, {"RK_FOLLOW_TRACE_DIR": ""}):
                with patch.dict(os.environ, {**ENABLED, "RK_FOLLOW_TRACE_DIR": tmp, **change}, clear=True):
                    with self.assertRaises(ValueError):
                        Flow("BRIDGE", SESSION)
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_explicit_matching_session_and_exclusive_trace(self):
        with TemporaryDirectory() as tmp, patch.dict(
                os.environ, {**ENABLED, "RK_FOLLOW_TRACE_DIR": tmp}, clear=True):
            flow = Flow("UPPER", SESSION)
            try:
                self.assertTrue(flow.lockstep)
                self.assertTrue(flow.fixed)
                with self.assertRaises(FileExistsError):
                    Flow("UPPER", SESSION)
            finally:
                flow.close()
            header = json.loads((Path(tmp) / "FLOW-UPPER.jsonl").read_text(encoding="utf8"))
            self.assertEqual(header["session"], SESSION)
            self.assertTrue(header["lockstep"])

    def test_only_exact_current_receipt_is_accepted_once(self):
        gate = FrameGate(SESSION)
        ack = receipt(SESSION, 10, "done")
        self.assertFalse(gate.receive(ack))
        gate.arm(10)
        with self.assertRaises(ValueError):
            gate.arm(11)
        for data in ("{}", "bad", receipt("other", 10, "done"), receipt(SESSION, 11, "done"),
                     receipt(SESSION, 9, "rate"), json.dumps([SESSION, 10.0, "done"]),
                     json.dumps([SESSION, 10, "unknown"])):
            self.assertFalse(gate.receive(data))
        self.assertTrue(gate.receive(ack))
        self.assertFalse(gate.receive(ack))
        self.assertFalse(gate.receive(receipt(SESSION, 10, "reject")))
        self.assertEqual(gate.result, "done")
