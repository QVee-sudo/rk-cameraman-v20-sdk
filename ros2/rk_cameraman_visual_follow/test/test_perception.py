import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from rk_cameraman_visual_follow import perception
from rk_cameraman_visual_follow.perception import PersonTracker, TargetLock, TrackedPerson


class TargetLockTests(unittest.TestCase):
    def test_short_missing_frame_preserves_id_but_a_second_miss_requires_confirmation(self):
        person = TrackedPerson(4, .91, (80., 20., 160., 180.))
        target = TargetLock(confirm_recovered=True)
        self.assertEqual(target.select([person]), person)
        self.assertIsNone(target.select([], allow_coast=True))
        self.assertEqual(target.status, "COASTING")
        self.assertEqual(target.select([person]), person)
        self.assertIsNone(target.select([], allow_coast=True))
        self.assertIsNone(target.select([], allow_coast=True))
        self.assertEqual(target.status, "LOST")
        self.assertIsNone(target.select([person]))
        self.assertEqual(target.status, "CONFIRMING")

    def test_coast_does_not_accept_a_different_visible_target(self):
        person = TrackedPerson(4, .91, (80., 20., 160., 180.))
        other = TrackedPerson(6, .91, (220., 20., 300., 180.))
        target = TargetLock(single_person_reacquire=True, confirm_recovered=True)
        self.assertEqual(target.select([person]), person)
        self.assertIsNone(target.select([other], [other.xyxy], [.91], allow_coast=True))
        self.assertEqual(target.status, "LOST")
        self.assertEqual(target.track_id, 4)

    def test_a_short_track_gap_with_a_consistent_raw_box_preserves_only_the_lease(self):
        person = TrackedPerson(4, .91, (80., 20., 160., 180.))
        target = TargetLock(single_person_reacquire=True, confirm_recovered=True)
        target.select([person])
        for _ in range(3):
            self.assertEqual(target.select([], [person.xyxy], [.91]), person)
        self.assertIsNone(target.select([], [person.xyxy], [.91], allow_coast=True))
        self.assertEqual(target.status, "COASTING")
        self.assertEqual(target.select([person]), person)

    def test_requires_one_candidate_then_keeps_original_id_across_loss(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        other = TrackedPerson(7, .94, (20., 30., 70., 155.))
        target = TargetLock()
        self.assertIsNone(target.select([original, other]))
        self.assertEqual(target.select([original]), original)
        self.assertIsNone(target.select([other]))
        self.assertEqual(target.select([other, original]), original)

    def test_uses_box_center_in_pixel_coordinates(self):
        self.assertEqual(TrackedPerson(4, .91, (80., 20., 160., 180.)).center, (120., 100.))

    def test_single_person_reacquires_after_three_confident_observations(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        reacquired = TrackedPerson(7, .94, (20., 30., 70., 155.))
        target = TargetLock(single_person_reacquire=True)
        self.assertEqual(target.select([original]), original)
        self.assertIsNone(target.select([]))
        self.assertIsNone(target.select([reacquired]))
        self.assertIsNone(target.select([reacquired]))
        self.assertEqual(target.select([reacquired]), reacquired)

    def test_reacquisition_confirmation_restarts_on_ambiguity_or_low_confidence(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        reacquired = TrackedPerson(7, .94, (20., 30., 70., 155.))
        weak = TrackedPerson(7, .49, reacquired.xyxy)
        other = TrackedPerson(8, .89, (175., 30., 230., 155.))
        target = TargetLock(single_person_reacquire=True)
        target.select([original])
        self.assertIsNone(target.select([reacquired]))
        self.assertIsNone(target.select([reacquired, other]))
        self.assertIsNone(target.select([reacquired]))
        self.assertIsNone(target.select([weak]))
        self.assertIsNone(target.select([reacquired]))
        self.assertEqual(target.select([reacquired, original]), original)
        self.assertIsNone(target.select([reacquired]))

    def test_single_person_bridges_up_to_three_current_detector_frames(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        target = TargetLock(single_person_reacquire=True)
        target.select([original])
        for offset in (5., 10., 15.):
            box = (80.+offset, 20., 160.+offset, 180.)
            self.assertEqual(target.select([], [box], [.92]), TrackedPerson(4, .92, box))
        self.assertIsNone(target.select([], [(100., 20., 180., 180.)], [.92]))
        self.assertEqual(target.select([original]), original)
        self.assertEqual(target.select([], [original.xyxy], [.92]).track_id, 4)

    def test_detector_bridge_rejects_ambiguous_missing_or_discontinuous_observations(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        cases = (
            ([], []),
            ([original.xyxy]*2, [.92]*2),
            ([original.xyxy], [.69]),
            ([(210., 20., 300., 180.)], [.92]),
            ([(100., 70., 140., 130.)], [.92]),
        )
        for boxes, scores in cases:
            with self.subTest(boxes=boxes, scores=scores):
                target = TargetLock(single_person_reacquire=True)
                target.select([original])
                self.assertIsNone(target.select([], boxes, scores))
                self.assertIsNone(target.select([], [original.xyxy], [.92]))

    def test_confirmed_tracker_identity_replaces_the_detector_bridge(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        candidate = TrackedPerson(7, .87, (90., 20., 170., 180.))
        target = TargetLock(single_person_reacquire=True)
        self.assertIsNone(target.select([], [candidate.xyxy], [.92]))
        self.assertEqual(target.select([original]), original)
        for _ in range(2):
            self.assertEqual(target.select([candidate], [candidate.xyxy], [.92]).track_id, 4)
        self.assertEqual(target.select([candidate], [candidate.xyxy], [.92]), candidate)

    def test_detector_bridge_disabled_for_default_target_lock(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        target = TargetLock()
        target.select([original])
        self.assertIsNone(target.select([], [original.xyxy], [.92]))

    def test_f2_rechecks_confidence_identity_and_geometry_even_for_the_same_id(self):
        person = TrackedPerson(4, .91, (80., 20., 160., 180.))
        weak = TrackedPerson(4, .59, person.xyxy)
        jump = TrackedPerson(4, .91, (230., 20., 310., 180.))
        stranger = TrackedPerson(5, .91, person.xyxy)
        target = TargetLock(confirm_recovered=True)
        self.assertEqual(target.select([person]), person)
        self.assertIsNone(target.select([]))
        self.assertEqual(target.status, "LOST")
        for observation in ([person], [weak], [stranger], [person], [jump], [person, stranger], [person], [person]):
            self.assertIsNone(target.select(observation))
        self.assertEqual(target.status, "CONFIRMING")
        self.assertEqual(target.select([person]), person)
        self.assertEqual(target.status, "TRACKING")

    def test_f2_single_person_confirms_new_id_without_an_extra_confirmation_window(self):
        original = TrackedPerson(4, .91, (80., 20., 160., 180.))
        candidate = TrackedPerson(7, .91, (90., 20., 170., 180.))
        target = TargetLock(single_person_reacquire=True, confirm_recovered=True)
        self.assertEqual(target.select([original]), original)
        target.interrupt()
        self.assertIsNone(target.select([candidate], [original.xyxy, candidate.xyxy], [.91, .91]))
        self.assertIsNone(target.select([candidate]))
        self.assertIsNone(target.select([candidate]))
        self.assertEqual(target.select([candidate]), candidate)


class CameraMotionTests(unittest.TestCase):
    @staticmethod
    def observe(yaw, pitch, height=30.):
        # 一个固定方向的人物被俯仰和偏航扰动的相机观测。
        forward = np.array((math.cos(pitch), 0., math.sin(pitch)))
        right = np.array((0., -1., 0.))
        optical_to_base = np.column_stack((right, np.cross(forward, right), forward))
        frame = SimpleNamespace(pose=(0., 0., yaw), intrinsics=(170., 170., 160., 120.),
                                base_from_optical=optical_to_base)
        ray = optical_to_base.T @ (math.cos(yaw), -math.sin(yaw), 0.)
        u, v = np.array((160., 120.))+170.*ray[:2]/ray[2]
        return frame, np.array([[u-5., v-height/2, u+5., v+height/2]])

    def test_sparse_association_compensates_rotation_and_returns_current_raw_box(self):
        class ShortGate:
            frame_id = 0
            last = None

            def update(self, boxes, scores):
                self.frame_id += 1
                if not len(boxes):
                    return []
                current = boxes[0]
                continuous = self.last is None or np.linalg.norm(current[:2]-self.last[:2]) <= 4.
                self.last = current
                return [SimpleNamespace(frame_id=self.frame_id, track_id=6 if continuous else 7,
                                        score=scores[0], tlbr=current)]

        tracker = PersonTracker.__new__(PersonTracker)
        tracker.cv2 = tracker.net = None
        tracker.single_person_reacquire = True
        tracker.confirm_recovered = True
        tracker._settings = None
        tracker.frame_hz = 5
        tracker._tracker_type = lambda *_args, **_kwargs: ShortGate()
        tracker.reset()
        rgb = np.zeros((240, 320, 3), dtype=np.uint8)
        for yaw, pitch in ((0., -.12), (.12, .02), (.14, .16), (.10, -.06), (.0, -.12)):
            frame, box = self.observe(yaw, pitch)
            with patch.object(perception, "detect_people", return_value=(box, np.array([.91]))):
                target = tracker.update(rgb, frame=frame)
            self.assertEqual(target, TrackedPerson(6, .91, tuple(box[0])))
        with patch.object(perception, "detect_people", return_value=(np.empty((0, 4)), np.empty(0))):
            self.assertIsNone(tracker.update(rgb, frame=frame))
        self.assertEqual(tracker.target.status, "LOST")
