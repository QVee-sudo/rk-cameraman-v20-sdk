import shlex
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import yaml

from rk_cameraman_sim import MotionCommand, Simulation
from rk_cameraman_sim.hil.transport import Link


class HilTransportTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.profile = Path(directory.name)/"board.yaml"

    def config(self, **options):
        self.profile.write_text(yaml.safe_dump(options), encoding="utf-8")
        return self.profile

    def test_configured_stdio_worker_runs_the_normal_control_loop(self):
        profile = self.config(transport="stdio", command=[sys.executable, "-B", "-u", "-m",
                              "rk_cameraman_sim.hil.worker"])
        with Simulation(hil=profile) as sim:
            for _ in range(20):
                sim.step(MotionCommand(.12))
            self.assertEqual(sim.hil_status["ticks"], 20)
            self.assertIsNone(sim.hil_status["fault"])
            self.assertAlmostEqual(sim.time_s - sim.observation.time_s, 1/sim.control_hz)

    def test_adb_usb_unavailable_does_not_attempt_network_connect(self):
        link = Link(self.config(transport="adb", device="USB-serial-example"))
        completed = subprocess.CompletedProcess([], 1, stdout="", stderr="not connected")
        with patch("rk_cameraman_sim.hil.transport.subprocess.run", return_value=completed) as run:
            with self.assertRaises(ConnectionError):
                link.open()
        run.assert_called_once()
        self.assertEqual(run.call_args.args[0][-3:], ("-s", "USB-serial-example", "get-state"))

    def test_ssh_worker_arguments_keep_the_board_path_intact(self):
        link = Link(self.config(transport="ssh", device="user@board.local", port=2222,
                                bundle="/srv/SDK board", python="/opt/board python/bin/python3"))
        with patch("rk_cameraman_sim.hil.transport.subprocess.Popen", side_effect=OSError) as launch:
            with self.assertRaises(OSError):
                link.open()
        command = launch.call_args.args[0]
        self.assertEqual(command[:2], ["ssh", "-T"])
        self.assertIn("2222", command)
        self.assertEqual(command[-2], "user@board.local")
        worker = shlex.split(command[-1])
        self.assertEqual(worker[:3], ["cd", "/srv/SDK board", "&&"])
        self.assertIn("/opt/board python/bin/python3", worker)
        self.assertIn("PYTHONPATH=/srv/SDK board/src:/srv/SDK board/site", worker)

    def test_rejects_unrecognized_config_keys(self):
        with self.assertRaisesRegex(ValueError, "key"):
            Link(self.config(transport="adb", device="USB-example", baudrate=115200))
