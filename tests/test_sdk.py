import math
import unittest
from importlib.resources import files
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from rk_cameraman_sim import MotionCommand, Simulation


class SimulationTests(unittest.TestCase):
    def test_control_clock_timeout_and_reset(self):
        with Simulation(command_timeout_s=.025) as sim:
            self.assertEqual(sim.reset().time_s, 0.)
            first = sim.step(MotionCommand(speed_m_s=.16))
            self.assertEqual(first.step_index, 8)
            self.assertAlmostEqual(first.time_s, 1/120)
            self.assertEqual(len(first.joints), 6)
            self.assertEqual(first.command.speed_m_s, .16)
            self.assertEqual(sim.step().command.speed_m_s, .16)
            self.assertEqual(sim.step().command.speed_m_s, .16)
            self.assertEqual(sim.step().command.speed_m_s, 0.)
            self.assertEqual(sim.reset().odometry.x_m, 0.)
            self.assertEqual(sim.step().command.speed_m_s, 0.)

    def test_explicit_stop_applies_on_next_tick(self):
        with Simulation() as sim:
            sim.step(MotionCommand(.1, .2))
            sim.stop()
            self.assertEqual(sim.step().command, MotionCommand())

    def test_room_speed_brakes_after_filtered_reference_settles(self):
        with Simulation("follow_room") as sim:
            rate = sim.control_hz
            for _ in range(4*rate):
                sim.step(MotionCommand(.32))
            self.assertGreater(sim.truth().axle_forward_speed_m_s, .30)
            sim.stop()
            for _ in range(round(.8*rate)):
                observation = sim.step()
                self.assertFalse(observation.guards)
            self.assertLess(abs(sim.truth().axle_forward_speed_m_s), .10)

    def test_finite_boundary(self):
        with self.assertRaises(ValueError):
            MotionCommand(speed_m_s=float("nan"))
        with self.assertRaises(ValueError):
            Simulation(command_timeout_s=0.)

    def test_zero_velocity_brakes_at_rated_track_speed(self):
        with Simulation("track", recovery="experimental") as sim:
            rate = sim.control_hz
            for _ in range(2*rate):
                sim.step()
            for _ in range(8*rate):
                sim.step(MotionCommand(3.))
            before = sim.truth()
            self.assertGreater(before.axle_forward_speed_m_s, 2.95)
            settled = 0
            for _ in range(round(3.2*rate)):
                observation = sim.step(MotionCommand())
                current = sim.truth()
                self.assertFalse(observation.guards)
                self.assertEqual(sim.recovery_phase, "drive")
                settled = settled+1 if abs(current.axle_forward_speed_m_s) <= .025 else 0
                if settled >= rate//2:
                    break
            self.assertGreaterEqual(settled, rate//2)
            self.assertLess(math.dist(current.axle_world_m[:2], before.axle_world_m[:2]), 3.1)
            self.assertEqual(sim.reset().speed_reference_m_s, 0.)
            self.assertEqual(sim.step().command, MotionCommand())

    def test_loads_custom_world_from_an_external_directory(self):
        original = Path(str(files("rk_cameraman_sim").joinpath("assets/worlds/flat.xml")))
        scene = ET.parse(original)
        for mesh in scene.findall("asset/mesh"):
            mesh.set("file", str((original.parent/mesh.get("file")).resolve()))
        ET.SubElement(scene.find("worldbody"), "geom", name="custom_box", type="box",
                      pos="1.5 1 .1", size=".1 .1 .1")
        with TemporaryDirectory() as directory:
            custom = Path(directory)/"custom.xml"
            scene.write(custom)
            with Simulation(world=custom) as sim:
                for _ in range(12):
                    observation = sim.step()
                self.assertEqual(observation.step_index, 96)
                self.assertFalse(observation.guards)


if __name__ == "__main__":
    unittest.main()
