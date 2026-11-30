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

    def test_finite_boundary(self):
        with self.assertRaises(ValueError):
            MotionCommand(speed_m_s=float("nan"))
        with self.assertRaises(ValueError):
            Simulation(command_timeout_s=0.)

    def test_assisted_braking_is_available_on_the_track(self):
        with self.assertRaises(ValueError):
            Simulation(braking="assisted")
        with self.assertRaises(ValueError):
            Simulation("track", braking="unknown")
        with Simulation("track", braking="assisted") as sim:
            for _ in range(5*sim.control_hz):
                sim.step(MotionCommand(1.5))
            sim.stop()
            for _ in range(sim.control_hz//2):
                observation = sim.step()
                self.assertFalse(observation.guards)
            # The assisted reference should ramp toward zero after a stop
            # request and continue smoothly through a renewed drive request.
            self.assertGreater(observation.speed_reference_m_s, 0.)
            self.assertLess(observation.speed_reference_m_s, 1.45)
            resumed = sim.step(MotionCommand(1.5))
            self.assertLess(abs(resumed.speed_reference_m_s-observation.speed_reference_m_s), .04)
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
