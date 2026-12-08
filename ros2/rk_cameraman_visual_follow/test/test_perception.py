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
