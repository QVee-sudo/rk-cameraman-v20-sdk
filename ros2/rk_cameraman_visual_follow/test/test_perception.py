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
