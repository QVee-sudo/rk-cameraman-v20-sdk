import math
import unittest

from rk_cameraman_sim import MotionCommand, Simulation
from rk_cameraman_sim.control.braking import BrakeTarget


class BrakingTests(unittest.TestCase):
    def test_enhanced_plan_inherits_applied_reference(self):
        with Simulation("track") as sim:
            applied = BrakeTarget(2., 2.8, -.08, -.03, .19)
            plan = sim._controller.brake._enhanced_plan(applied)
            self.assertIsNotNone(plan)
            for start, expected in zip(plan.sample(), applied):
                self.assertAlmostEqual(start, expected, places=12)
            self.assertAlmostEqual(plan.sample(plan.duration).speed, 0., places=12)

    def test_zero_linear_speed_keeps_a_valid_turn_command(self):
        with Simulation("track") as sim:
            for _ in range(sim.control_hz):
                observation = sim.step(MotionCommand(0., .25))
            self.assertGreater(observation.odometry.yaw_rate_rad_s, .2)
            self.assertEqual(sim._controller.brake.state, "NORMAL")

    def test_stop_recovers_after_acceleration_or_turning(self):
        for yaw_rate in (0., .35):
            with self.subTest(yaw_rate=yaw_rate), Simulation("track") as sim:
                rate = sim.control_hz
                for _ in range(2*rate):
                    sim.step(MotionCommand())
                for _ in range(8*rate):
                    sim.step(MotionCommand(2.6, yaw_rate))
                for _ in range(2*rate):
                    sim.step(MotionCommand(3., yaw_rate))
                    before = sim.truth()
                    if before.axle_forward_speed_m_s >= 2.995:
                        break
                self.assertAlmostEqual(before.axle_forward_speed_m_s, 3., delta=.02)
                self.assertGreater(sim._controller.ref._last_acceleration, .02)

                settled = 0
                for _ in range(round(4.60*rate)):
                    observation = sim.step(MotionCommand())
                    current = sim.truth()
                    self.assertFalse(observation.guards)
                    self.assertEqual(current.room_contacts, 0)
                    settled = settled+1 if abs(current.axle_forward_speed_m_s) <= .025 else 0
                    if settled >= rate//2:
                        break
                self.assertGreaterEqual(settled, rate//2)
                self.assertLess(math.dist(current.axle_world_m[:2], before.axle_world_m[:2]), 5.2)


if __name__ == "__main__":
    unittest.main()
