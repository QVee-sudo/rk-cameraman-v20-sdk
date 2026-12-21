"""The ROS lease and explicit withdrawal still bound lockstep references."""

from unittest import TestCase

from rk_cameraman_follow.reference_policy import ReferenceAuthority, observation_fresh


class ReferenceTimeTest(TestCase):
    def policy(self, lock):
        return ReferenceAuthority({"boot": "b"}, dict(
            manual_session=True, visual_lockstep=lock, max_speed_m_s=3.,
            observation_sim_ms=300, observation_wall_ms=800,
            reference_sim_ms=600, reference_wall_ms=800))

    def move(self):
        return dict(context={"boot": "b"}, id="b/1", sequence=1, action=0,
                    source_sim=1_000_000_000, issued_sim=1_100_000_000, expires_sim=1_300_000_000,
                    source_wall=10_000_000_000, issued_wall=10_100_000_000, expires_wall=10_800_000_000,
                    path=[[0., 0., 0.], [1., 0., 0.]], speed_limit=1., has_gimbal=False)

    def test_pause_and_actual_ros_expiry(self):
        for lock in (False, True):
            with self.subTest(lock=lock):
                policy = self.policy(lock)
                self.assertEqual(policy.receive(self.move(), 1_100_000_000, 10_100_000_000), "ACCEPTED")
                self.assertEqual(bool(policy.current(1_100_000_000, 11_000_000_000)), lock)
                self.assertEqual(observation_fresh(policy.cfg, 100_000_000, 900_000_000), lock)
                self.assertFalse(observation_fresh(policy.cfg, 300_000_001, 1))
                self.assertIsNone(policy.current(1_300_000_000, 11_000_000_000))

    def test_expired_on_arrival_and_unsafe_renewal(self):
        for lock in (False, True):
            policy = self.policy(lock)
            for bad in [dict(expires_sim=1_300_000_001), dict(issued_wall=10_200_000_000)]:
                self.assertEqual(policy.receive(dict(self.move(), **bad), 1_100_000_000, 10_100_000_000),
                                 "REJECTED_CONTEXT_OR_EXPIRY")
            self.assertEqual(policy.receive(self.move(), 1_300_000_000, 10_200_000_000),
                             "REJECTED_CONTEXT_OR_EXPIRY")

    def test_revoke_or_clock_rewind_cannot_resurrect_motion(self):
        for withdrawal in (True, False):
            policy = self.policy(True)
            self.assertEqual(policy.receive(self.move(), 1_100_000_000, 11_000_000_000), "ACCEPTED")
            if withdrawal:
                stop = dict(self.move(), action=1, sequence=2, id="b/2")
                self.assertEqual(policy.receive(stop, 1_100_000_000, 11_000_000_000), "REVOKED")
            else:
                policy.clock(1_000_000_000)
            self.assertIsNone(policy.current(1_100_000_000, 11_000_000_000))
