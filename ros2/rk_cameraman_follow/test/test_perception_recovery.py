"""Offline checks of the frame protocol and STARK state handoff, without ROS or weights."""
import copy
import hashlib
import json
import os
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from rk_cameraman_follow.perception import recovery_policy as policy
from rk_cameraman_follow.perception import warm_server
from rk_cameraman_follow.perception.bearing_recovery import Recovery, probe
from rk_cameraman_follow.perception.tracker import PersonTracker, validate_frame


INITIAL = [140., 60., 40., 110.]
SIDE = [235., 60., 40., 110.]
COSTS = dict(preprocessMs=1., inferenceMs=1., postprocessMs=1.)


def request(idx, *, mode="visual", angle=0., source="sim", force=False, accepted=True):
    stamp = idx * 100_000_000
    return dict(
        op="frame", requestId=f"s-{idx}", selectionId="s/person", shotEpoch=1, modelRunId="s/model",
        frame=dict(schema="v1-public-frame/0.1", runId="s", streamId="s/rgb", frameIndex=idx,
                   capturedAtSimSeconds=idx/10, imagePath=f"s/public/rgb/{idx:04d}.png",
                   width=320, height=240, imageSha256=hashlib.sha256(str(idx).encode()).hexdigest()),
        previousAccepted=accepted, recoveryMode=mode,
        recovery=dict(mode="B", fx=240., cx=160., forceLost=force, source=source,
                      bearingRad=angle, errorRad=.087, stampNs=stamp, validUntilNs=stamp+300_000_000))


def people(*boxes):
    return dict(detections=[dict(classId=0, bboxPixels=b, score=.95) for b in boxes])


class Template:
    def __init__(self, data):
        self.data = data

    def detach(self):
        return self

    cpu = contiguous = numpy = detach

    def tobytes(self):
        return self.data


class Fixture:
    """Tracking mutates the secondary template on purpose to test isolation."""
    def __init__(self):
        self.recovery = Recovery("B")
        self.tracker = SimpleNamespace(state=None, frame_id=0, update_intervals=[200])
        self.selection = dict(selectionId="s/person", logicalSubjectId="selected-person", initBoxPixels=INITIAL)
        self.stark = SimpleNamespace(tracker=self.tracker, current="s/rgb", initialized={"s/rgb"},
                                     inputs=[], outputs=[], crops=[], prems=0., process=self.track)
        self.calls = SimpleNamespace(ms=0., counts={}, context={})
        self.dets = people(INITIAL)
        self.detector = SimpleNamespace(process=lambda *_: (self.dets, COSTS))
        self.previous = None
        self.normal_box, self.score = INITIAL, .93
        self.probes = []
        self.starts = []

    def track(self, rgb, frame, selection):
        tr = self.tracker
        if not frame["frameIndex"]:
            tr.state = list(INITIAL)
            tr.z_dict1 = dict(z=Template(b"initial"))
            tr.z_dict_list = [tr.z_dict1, copy.deepcopy(tr.z_dict1)]
            return dict(initialization=True, state="uninitialized", bboxPixels=None), COSTS
        tr.frame_id += 1
        probing = self.calls.context["phase"] == "search-probe"
        if probing:
            self.probes.append((list(tr.state), tr.z_dict_list[1]["z"].data))
        else:
            self.starts.append((list(tr.state), tr.z_dict_list[1]["z"].data))
        box = list(tr.state if probing else self.normal_box)
        tr.z_dict_list[1]["z"].data = b"side-effect"
        score = .9 if probing else self.score
        tr.state = box
        return dict(initialization=False, state="tracked" if score > .25 else "lost",
                    rawBBox=box, bboxPixels=box if score > .25 else None, rawScore=score,
                    processingIndex=tr.frame_id, crops=[dict(inputBox=box)], networkInputs=[]), COSTS

    def step(self, i, **opts):
        req = request(i, **opts)
        validate_frame(req, self.previous, Path.cwd().resolve())
        policy.check_profile(req, req["recoveryMode"])
        info = self.recovery.validate(req, self.previous)
        self.previous = req
        self.calls.context = {}
        return self.recovery.step(self, None, req, info, None, time.perf_counter_ns(), {}, 0.)[0]


@patch.dict(os.environ, {"RK_FOLLOW_LOCKSTEP": "0"})
class SearchTest(unittest.TestCase):
    def test_relock_only_after_pair_and_consumer_acceptance(self):
        f = Fixture()
        self.assertTrue(f.step(0)["initialization"])
        self.assertEqual(f.step(1)["recovery"]["phase"], "tracking")
        f.normal_box = SIDE
        f.dets = people(INITIAL, SIDE)
        before = f.selection
        candidate = f.step(2)
        self.assertEqual(candidate["recovery"]["trigger"], "bearing-disagreement")
        self.assertEqual(candidate["recovery"]["phase"], "pending")
        self.assertIsNone(candidate["bboxPixels"])
        recovered = f.step(3)
        self.assertEqual(recovered["recovery"]["phase"], "recovered")
        self.assertEqual(recovered["bboxPixels"], INITIAL)
        self.assertIs(before, f.selection)
        self.assertEqual(f.probes, [(INITIAL, b"initial")]*2)
        f.normal_box = INITIAL
        reply = f.step(4)
        self.assertTrue(reply["recovery"]["previousRecoveryCommitted"])
        self.assertEqual(f.starts[-1], (INITIAL, b"initial"))
        self.assertEqual(reply["recovery"]["attempt"], 1)
        f.score = .26
        self.assertEqual(f.step(5)["recovery"]["attempt"], 2)

    def test_rejected_pair_does_not_move_tracker_or_renew_budget(self):
        f = Fixture()
        f.step(0)
        f.dets = people(SIDE)
        f.step(1, angle=None, force=True)
        answer = f.step(2, angle=None)
        self.assertEqual(answer["bboxPixels"], SIDE)
        self.assertEqual(f.tracker.state, INITIAL)
        after = f.step(3, angle=None, accepted=False)
        self.assertFalse(after["recovery"]["previousRecoveryCommitted"])
        self.assertEqual(after["recovery"]["lostAtNs"], 100_000_000)
        self.assertEqual(after["recovery"]["attempt"], 1)
        self.assertIsNone(after["bboxPixels"])
        self.assertEqual(f.tracker.state, INITIAL)
        self.assertEqual(f.step(4, angle=None)["recovery"]["phase"], "pending")
        self.assertEqual(f.step(5, angle=None)["recovery"]["phase"], "recovered")
        f.normal_box = SIDE
        f.step(6, angle=None)
        self.assertEqual(f.starts[-1], (SIDE, b"initial"))

    def test_rejected_pending_is_not_pair_evidence(self):
        f = Fixture()
        f.step(0)
        self.assertEqual(f.step(1, force=True)["recovery"]["phase"], "pending")
        self.assertIsNone(f.step(2, accepted=False)["bboxPixels"])
        self.assertEqual(f.step(3)["recovery"]["phase"], "pending")
        self.assertEqual(f.step(4)["recovery"]["phase"], "recovered")

    def test_rejected_track_requires_new_evidence(self):
        f = Fixture()
        f.step(0)
        f.step(1)
        x = f.step(2, accepted=False)
        self.assertEqual(x["recovery"]["trigger"], "previous-rejected")
        self.assertIsNone(x["bboxPixels"])
        self.assertEqual(len(f.starts), 1)
        self.assertEqual(f.step(3)["recovery"]["phase"], "recovered")

    def test_probes_do_not_share_state(self):
        f = Fixture()
        f.step(0)
        f.dets = people(INITIAL, SIDE)
        x = f.step(1, force=True, angle=None)
        self.assertEqual(x["recovery"]["reason"], "ambiguous")
        self.assertEqual(f.probes, [(INITIAL, b"initial"), (SIDE, b"initial")])
        self.assertEqual((f.tracker.state, f.tracker.frame_id), (INITIAL, 0))
        f.dets = people(*([INITIAL]*5))
        f.step(2)
        self.assertEqual(f.step(3)["recovery"]["reason"], "candidate-overflow")
        self.assertEqual(len(f.probes), 2)

    def test_probe_exception_restores_tracker(self):
        f = Fixture()
        f.step(0)
        def fail(*args):
            f.tracker.z_dict_list[1]["z"].data = b"bad"
            raise RuntimeError("expected failure")
        f.stark.process = fail
        f.calls.context = {"phase": "before"}
        with self.assertRaises(RuntimeError):
            probe(f, None, request(1)["frame"], dict(detectorBox=SIDE, candidateId="yolo-0"),
                  f.recovery.templates)
        self.assertEqual(f.tracker.state, INITIAL)
        self.assertEqual(f.tracker.z_dict_list[1]["z"].data, b"initial")
        self.assertEqual(f.calls.context, {"phase": "before"})

    def test_search_timeout_and_reset(self):
        f = Fixture()
        f.step(0)
        f.score = .1
        f.dets = people()
        for i in range(1, 153):
            last = f.step(i)
        self.assertEqual(last["recovery"]["phase"], "timeout")
        self.assertFalse(last["recovery"]["detectorRan"])
        self.assertIsNone(last["bboxPixels"])
        self.assertLessEqual(last["recovery"]["searchStep"], policy.MAX_SCANS)
        f.recovery.reset()
        self.assertIsNone(f.recovery.templates)
        self.assertIsNone(f.recovery.provisional)
        self.assertEqual(f.recovery.search.attempt, 0)

    def test_hint_age_and_non_independent_history(self):
        r = request(5)
        for stamp in (200_000_000, 510_000_000):
            r["recovery"].update(stampNs=stamp, validUntilNs=stamp+300_000_000)
            self.assertIsNone(policy.observation(r, "B")[1])
        f = Fixture()
        f.step(0)
        f.normal_box = SIDE
        self.assertEqual(f.step(1, source="history")["recovery"]["phase"], "tracking")


class ProtocolTest(unittest.TestCase):
    def test_profiles_and_disabled_wire(self):
        req = request(0)
        old = {k: v for k, v in req.items() if k not in ("recovery", "recoveryMode", "previousAccepted")}
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(policy.configured_mode(), "off")
            policy.check_profile(old, policy.configured_mode())
            with self.assertRaises(ValueError):
                policy.check_profile(req, "off")
            for mode in ("visual", "magnetic"):
                os.environ["RK_FOLLOW_RECOVERY"] = mode
                self.assertEqual(policy.configured_mode(), mode)
                with self.assertRaises(ValueError):
                    policy.check_profile(old, mode)
                policy.check_profile(dict(req, recoveryMode=mode), mode)
            os.environ["RK_FOLLOW_RECOVERY"] = "unknown"
            with self.assertRaises(ValueError):
                policy.configured_mode()

    def test_reject_cross_session_or_profile_before_model(self):
        req = request(0)
        for bad in (dict(frame=dict(req["frame"], imagePath="other/public/rgb/0000.png")),
                    dict(frame=dict(req["frame"], streamId="other/rgb")), dict(shotEpoch=2),
                    dict(modelRunId="other/model"), dict(selectionId="other/person"),
                    dict(previousAccepted=1), dict(recoveryMode="magnetic"),
                    dict(recovery=dict(req["recovery"], mode="C")),
                    dict(recovery=dict(req["recovery"], extra=1))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                policy.check_profile(dict(req, **bad), "visual")
        with self.assertRaises(ValueError):
            validate_frame(request(2), req, Path.cwd().resolve())
        same_time = request(1)
        same_time["frame"]["capturedAtSimSeconds"] = 0.
        with self.assertRaises(ValueError):
            validate_frame(same_time, req, Path.cwd().resolve())

    def test_bind_reply_to_frame_selection_and_hint(self):
        req = request(1)
        result = {k: req[k] for k in ("shotEpoch", "requestId", "modelRunId", "selectionId", "recoveryMode")}
        result.update(req["frame"])
        result.update(schema="v1-model-result/0.1", sourceFrameIndex=1, status="ok",
                      recovery=dict(mode="B", phase="recovered", attempt=1, cue=req["recovery"],
                                    hintUsed=True, reacquired=True),
                      state="tracked", rawScore=.93, initialization=False, bboxPixels=INITIAL)
        policy.check_reply(req, result)
        for changes in (dict(shotEpoch=True), dict(imageSha256="other"), dict(sourceFrameIndex=0),
                        dict(selectionId="other/person"), dict(width=640), dict(recoveryMode="magnetic"),
                        dict(rawScore=.34), dict(rawScore=float("nan")),
                        dict(recovery=dict(result["recovery"], phase="pending")),
                        dict(recovery=dict(result["recovery"], cue=request(2)["recovery"]))):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                policy.check_reply(req, dict(result, **changes))

    def test_warmup_report_requires_actual_worker_and_profile(self):
        def warm(_, report):
            report["trackingStateReset"] = True

        for mode, loaded, worker, ok in (
            ("off", None, None, True),
            ("visual", "visual", Recovery("B"), True),
            ("magnetic", "magnetic", Recovery("B"), True),
            ("visual", None, None, False),
            ("visual", "magnetic", Recovery("B"), False),
            ("visual", "visual", None, False),
            ("off", "off", Recovery("B"), False),
            ("magnetic", "magnetic", Recovery("C", object()), False),
        ):
            def load(cfg, root, out):
                out.mkdir()
                if loaded is None:
                    return SimpleNamespace()
                return SimpleNamespace(recovery_mode=loaded, recovery=worker)

            with self.subTest(mode=mode, loaded=loaded, worker=worker), TemporaryDirectory() as td:
                folder = Path(td)/"model"
                with patch.dict(os.environ, {"RK_FOLLOW_RECOVERY": mode}), patch.object(warm_server, "_warm", warm):
                    if ok:
                        warm_server._load_ready(load, {}, Path(td), folder)
                    else:
                        with self.assertRaises(RuntimeError):
                            warm_server._load_ready(load, {}, Path(td), folder)
                report = json.loads((folder/"WARMUP.json").read_bytes())
                self.assertEqual(report["inferenceReady"], ok)
                self.assertEqual(report["trackingStateReset"], ok)
                if ok:
                    self.assertEqual(report["recoveryMode"], mode)

    def test_reset_clears_even_uncommitted_state(self):
        f = Fixture()
        f.step(0)
        f.step(1, force=True)
        f.step(2)
        self.assertIsNotNone(f.recovery.provisional)
        f.stark.failed = set()
        f.permitted = f.used_runs = set()
        f.sequence = 0
        f.reset = lambda: None
        with self.assertRaisesRegex(RuntimeError, "live recovery"):
            warm_server._reset(f)
        f.reset = lambda: PersonTracker.reset(f)
        warm_server._reset(f)
        self.assertIsNone(f.recovery.provisional)
        self.assertIsNone(f.recovery.templates)
        self.assertIsNone(f.selection)
        self.assertIsNone(f.previous)
        self.assertIsNone(f.tracker.state)

    def test_lockstep_requires_matching_session(self):
        env = dict(RK_FOLLOW_LOCKSTEP="1", RK_FOLLOW_LOCKSTEP_SESSION="other", RK_FOLLOW_FLOW_MODE="fix")
        with patch.dict(os.environ, env):
            with self.assertRaises(ValueError):
                Fixture().step(0)
            os.environ["RK_FOLLOW_LOCKSTEP_SESSION"] = "s"
            f = Fixture()
            f.step(0)
            f.step(1, force=True)
            f.recovery.previous_arrival -= 900_000_000
            meta = f.step(2)["recovery"]
            self.assertTrue(meta["previousRosExpired"])
            self.assertEqual(meta["phase"], "pending")

    def test_non_lockstep_wall_expiry_breaks_pair(self):
        with patch.dict(os.environ, {}, clear=True):
            f = Fixture()
            f.step(0)
            f.step(1, force=True)
            f.recovery.previous_arrival -= 900_000_000
            x = f.step(2)
            self.assertTrue(x["recovery"]["previousWallExpired"])
            self.assertEqual(x["recovery"]["phase"], "pending")
            self.assertIsNone(x["bboxPixels"])


if __name__ == "__main__":
    unittest.main()
