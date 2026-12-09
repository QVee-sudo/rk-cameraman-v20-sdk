import unittest

from rk_cameraman_sim import MotionCommand, SafetyStop, Simulation


class MotionCommandTests(unittest.TestCase):
    def test_stop_is_latched_until_a_fresh_valid_release_from_its_owner(self):
        source = "navigation"
        stop = SafetyStop(True, "obstacle")
        release = SafetyStop(False)
        with Simulation("track") as sim:
            sim.step(MotionCommand(.5, .2, source=source, stamp_s=0., safety_stop=stop))
            for packet in (
                MotionCommand(.5, .2, source=source, stamp_s=0., safety_stop=release),
                MotionCommand(.5, .2, source="manual", stamp_s=1/120, safety_stop=release),
                MotionCommand(.5, .2, source=source, stamp_s=2/120),
                MotionCommand(.5, .2, source=source, stamp_s=3/120, valid=False, safety_stop=release),
            ):
                command = sim.step(packet).command
                self.assertEqual((command.speed_m_s, command.yaw_rate_rad_s), (0., 0.))
                self.assertEqual(command.safety_stop, stop)
            command = sim.step(MotionCommand(.5, .2, source=source, stamp_s=sim.time_s,
                                            safety_stop=release)).command
            self.assertEqual((command.speed_m_s, command.yaw_rate_rad_s), (.5, .2))

    def test_repetition_does_not_keep_an_old_packet_alive(self):
        with Simulation("track", command_timeout_s=.025) as sim:
            packet = MotionCommand(.5, stamp_s=0.)
            self.assertEqual(sim.step(packet).command.speed_m_s, .5)
            for _ in range(3):
                observation = sim.step(packet)
            self.assertEqual(observation.command.speed_m_s, 0.)
            self.assertFalse(observation.command.valid)
            self.assertEqual(sim.step(MotionCommand(.7, stamp_s=sim.time_s)).command.speed_m_s, .7)

    def test_concurrent_stop_owners_clear_independently(self):
        with Simulation() as sim:
            for source in ("depth", "operator"):
                sim.step(MotionCommand(source=source, stamp_s=sim.time_s,
                                       safety_stop=SafetyStop(True, source)))
            sim.step(MotionCommand(.2, source="depth", stamp_s=sim.time_s, safety_stop=SafetyStop(False)))
            self.assertEqual(sim.observation.command.safety_stop, SafetyStop(True, "operator"))
            sim.step(MotionCommand(.2, source="operator", stamp_s=sim.time_s, safety_stop=SafetyStop(False)))
            self.assertEqual(sim.observation.command.speed_m_s, .2)

    def test_safety_metadata_survives_the_hil_command_packet(self):
        from rk_cameraman_sim.hil.wire import decode, frame_bytes, pack_command, unpack_command

        command = MotionCommand(.4, -.2, stamp_s=8., source="depth",
                                safety_stop=SafetyStop(True, "obstacle"), sequence=42)
        self.assertEqual(unpack_command(decode(frame_bytes({"cmd": pack_command(command)}))["cmd"]), command)

    def test_higher_sequence_can_assert_safety_at_the_same_clock_stamp(self):
        with Simulation() as sim:
            sim.step(MotionCommand(.2, stamp_s=0., sequence=20))
            stop = SafetyStop(True, "depth failed")
            obs = sim.step(MotionCommand(stamp_s=0., sequence=21, safety_stop=stop))
            self.assertEqual(obs.command.safety_stop, stop)
            obs = sim.step(MotionCommand(.2, stamp_s=0., sequence=20, safety_stop=SafetyStop(False)))
            self.assertEqual(obs.command.safety_stop, stop)

    def test_dangerous_stop_has_priority_over_reference_interlock(self):
        with Simulation() as sim:
            pairing = SafetyStop(True, "reference limit", rapid=False)
            danger = SafetyStop(True, "obstacle")
            sim.step(MotionCommand(source="nav2", stamp_s=0., safety_stop=pairing))
            obs = sim.step(MotionCommand(source="obstacle", stamp_s=sim.time_s, safety_stop=danger))
            self.assertEqual(obs.command.safety_stop, danger)
            self.assertIsNotNone(obs.motion_reference)
