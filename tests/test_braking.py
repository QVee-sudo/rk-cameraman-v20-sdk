import math
import unittest

from rk_cameraman_sim import MotionCommand, Simulation
from rk_cameraman_sim.control.braking import BrakeTarget


class BrakingTests(unittest.TestCase):
    def test_high_speed_steady_brake_keeps_first_speed_bump_below_point_two(self):
        with Simulation("track") as sim:
            plan = sim._controller.brake._stop_plan(0., 3., 0., 0.)
            self.assertEqual(plan.sample(), BrakeTarget(0., 3., 0., 0., 0.))
            samples = [3.] + [plan.sample(1/sim.control_hz).speed for _ in range(45)]
            self.assertLess(max(samples), 3.20)
            self.assertLess(samples[-1], 2.90)
            self.assertLess(max(b-a for a, b in zip(samples, samples[1:]))*sim.control_hz, 2.3)
            terminal = plan.sample(plan.duration)
            self.assertAlmostEqual(terminal.speed, 0., places=10)
            self.assertAlmostEqual(terminal.pitch, 0., places=10)
            self.assertAlmostEqual(terminal.pitch_rate, 0., places=10)

    def test_staged_entry_respects_pitch_rate_margin_and_wheel_budget(self):
        with Simulation("track") as sim:
            brake = sim._controller.brake
            for speed, pitch, rate, budget in ((2.8, math.radians(4.), .2, 2.42), (3., 0., 0., .5)):
                with self.subTest(speed=speed, budget=budget):
                    state = (0., speed, pitch, rate)
                    limited = brake._stop_plan(*state, wheel_budget=budget)
                    stock = brake._stop_plan(*state, rapid=False)
                    for _ in range(50):
                        self.assertEqual(limited.sample(1/120), stock.sample(1/120))

    def test_rapid_stop_releases_forward_lean_earlier_while_pitch_is_settling(self):
        def forward_acceleration(rapid):
            with Simulation("track") as sim:
                generator = sim._controller.reference
                generator.ref.speed = 3.
                generator.acceleration = .58
                generator.advance(0., 0., (0., 3., .14, 0.), True, True, 0., 2.42, 0.,
                                  rapid, sim._controller.policy.theta_eq)
                self.assertIsNone(generator.brake._plan)
                return generator.acceleration

        self.assertLess(forward_acceleration(True), forward_acceleration(False)-.02)

    def test_rejoin_uses_current_brake_reference_and_releases_shallow_pitch_early(self):
        with Simulation("track") as sim:
            controller = sim._controller
            brake = controller.brake
            applied = BrakeTarget(2., 2.8, -.03, -.08, .12)
            brake._plan = brake._enhanced_plan(applied)
            brake._plan.sample(.025)
            applied = brake._plan.sample()
            brake.prepare(controller.ref, 2.8, (2., 2.8, -.03, -.08), True,
                          stopping=False, supported=True, yaw_rate=0., applied=applied,
                          wheel_budget=2.42, traction_residual=0.)
            self.assertLess(brake._plan.duration, .90)
            for new, old in zip(brake._plan.sample(), applied):
                self.assertAlmostEqual(new, old, places=12)

    def test_nonzero_brake_reaches_the_requested_speed_with_neutral_pitch(self):
        with Simulation("track") as sim:
            brake = sim._controller.brake
            applied = BrakeTarget(2., 3., 0., 0., 0.)
            for goal in (2., 1.):
                with self.subTest(goal=goal):
                    plan = brake._moving_plan(applied, goal, (2., 3., 0., 0.), 2.42)
                    self.assertEqual(plan.sample(), applied)
                    end = plan.sample(plan.duration)
                    self.assertAlmostEqual(end.speed, goal, places=12)
                    self.assertAlmostEqual(end.pitch, 0., places=12)
                    self.assertAlmostEqual(end.pitch_rate, 0., places=12)

    def test_brake_rejoin_preserves_reference_and_reaches_new_target(self):
        with Simulation("track") as sim:
            brake = sim._controller.brake
            applied = BrakeTarget(2., 2.2, -.14, 0., .28)
            plan = brake._rejoin_plan(applied, 2., (2., 2.2, -.14, 0.), 2.42)
            self.assertIsNotNone(plan)
            for new, old in zip(plan.sample(), applied):
                self.assertAlmostEqual(new, old, places=12)
            self.assertAlmostEqual(plan.sample(plan.duration).speed, 2., places=12)

    def test_enhanced_plan_inherits_applied_reference(self):
        with Simulation("track") as sim:
            applied = BrakeTarget(2., 2.8, -.08, -.03, .19)
            plan = sim._controller.brake._enhanced_plan(applied)
            self.assertIsNotNone(plan)
            for start, expected in zip(plan.sample(), applied):
                self.assertAlmostEqual(start, expected, places=12)
            self.assertAlmostEqual(plan.sample(plan.duration).speed, 0., places=12)

    def test_new_rapid_stop_preempts_release_of_the_previous_stop(self):
        with Simulation("track") as sim:
            controller = sim._controller
            brake = controller.brake
            applied = BrakeTarget(2., 2.95, -.125, .565, -1.15)
            brake._plan = brake._enhanced_plan(applied).release(.90)
            brake._releasing = True
            brake._last_request = 1.732
            brake.prepare(controller.ref, 0., (2., 2.95, -.125, .565), True,
                          stopping=True, supported=True, yaw_rate=0., applied=applied,
                          wheel_budget=2.42, traction_residual=0., rapid_stop=True)
            self.assertEqual(brake.reason, "enhanced")
            self.assertFalse(brake._releasing)
            for new, old in zip(brake._plan.sample(), applied):
                self.assertAlmostEqual(new, old, places=12)

    def test_zero_linear_speed_keeps_a_valid_turn_command(self):
        with Simulation("track") as sim:
            for _ in range(sim.control_hz):
                observation = sim.step(MotionCommand(0., .25))
            self.assertGreater(observation.odometry.yaw_rate_rad_s, .2)
            self.assertEqual(sim._controller.brake.state, "NORMAL")

    def test_traction_mismatch_blocks_enhancement_and_false_standstill(self):
        with Simulation("track") as sim:
            controller = sim._controller
            brake = controller.brake
            applied = BrakeTarget(2., 2.8, -.06, 0., -.2)

            def update(speed, residual):
                brake.prepare(controller.ref, 0., (2., speed, -.06, 0.), True,
                              stopping=True, supported=True, yaw_rate=0., applied=applied,
                              wheel_budget=2.42, traction_residual=residual)

            update(2.8, .6)
            self.assertTrue(brake.traction_limited)
            for _ in range(sim.control_hz):
                update(0., 0.)
            self.assertEqual(brake.reason, "traction_mismatch")
            self.assertEqual(brake.state, "BRAKING")
            self.assertIsNone(brake.target(1/sim.control_hz))

    def test_standstill_state_ignores_small_velocity_rebound(self):
        with Simulation("track") as sim:
            controller = sim._controller
            brake = controller.brake
            applied = BrakeTarget(0., 0., 0., 0., 0.)

            def update(speed):
                brake.prepare(controller.ref, 0., (0., speed, 0., 0.), True,
                              stopping=True, supported=True, yaw_rate=0., applied=applied,
                              wheel_budget=2.42, traction_residual=0.)

            for _ in range(sim.control_hz):
                update(.024)
            self.assertEqual(brake.state, "STOPPED")
            update(.026)
            self.assertEqual(brake.state, "STOPPED")
            update(.045)
            self.assertEqual(brake.state, "BRAKING")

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
