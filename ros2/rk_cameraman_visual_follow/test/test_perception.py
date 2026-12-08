import unittest

from rk_cameraman_visual_follow.perception import TargetLock, TrackedPerson


class TargetLockTests(unittest.TestCase):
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
