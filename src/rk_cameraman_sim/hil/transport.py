"""硬件在环工作进程共用的标准输入输出传输层。"""
import os
import select
import shlex
import subprocess
import sys
import time

from .config import adb_device as adb_device, load_connection
from .wire import MAX_LINE, decode, frame_bytes


BUNDLE = "/data/local/tmp/rk-v20-hil/current"
WORKER = "rk_cameraman_sim.hil.worker"
ADB = ("adb", "-H", "127.0.0.1", "-P", "5037")


class Link:
    """管理工作进程，通过管道交换长度受限的消息帧。"""

    def __init__(self, endpoint):
        self.config = load_connection(endpoint)
        self.device = self.config.device if self.config.transport == "adb" else None
        self.connected_here = False
        self.child = None
        self.buffer = b""

    def open(self):
        if self.child is not None:
            return
        transport = self.config.transport
        if transport == "loopback":
            command = [sys.executable, "-B", "-u", "-m", WORKER]
        elif transport == "stdio":
            command = self.config.command
        elif transport == "adb":
            command = self._board_command()
        else:
            command = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
            if self.config.port is not None:
                command += ["-p", str(self.config.port)]
            command += ["--", self.config.device, self._worker_command()]
        self.child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self.buffer = b""
        os.set_blocking(self.child.stdin.fileno(), False)
        os.set_blocking(self.child.stdout.fileno(), False)

    def _board_command(self):
        device = self.device
        state = subprocess.run((*ADB, "-s", device, "get-state"), capture_output=True, text=True, timeout=5)
        if state.stdout.strip() != "device":
            if ":" not in device:
                raise ConnectionError(f"ADB USB device {device} is unavailable or unauthorized")
            reply = subprocess.run((*ADB, "connect", device), capture_output=True, text=True, timeout=8)
            self.connected_here = reply.stdout.startswith(f"connected to {device}")
            if not self.connected_here and not reply.stdout.startswith(f"already connected to {device}"):
                detail = reply.stdout.strip() or reply.stderr.strip()
                raise ConnectionError(f"ADB could not connect to {device}: {detail}")

        return [*ADB, "-s", device, "shell", "-T", self._worker_command()]

    def _worker_command(self):
        bundle = self.config.bundle or BUNDLE
        cpu = str(self.config.cpu) if self.config.cpu is not None else os.environ.get("RK_V20_HIL_CPU")
        command = []
        if cpu is not None:
            if not cpu.isascii() or not cpu.isdecimal():
                raise ValueError("RK_V20_HIL_CPU must be one numeric board CPU index")
            command += ["taskset", "-c", cpu]
        command += ["env", "OPENBLAS_NUM_THREADS=1", "OMP_NUM_THREADS=1",
                    f"PYTHONPATH={bundle}/src:{bundle}/site", self.config.python, "-B", "-u", "-m", WORKER]
        return f"cd {shlex.quote(bundle)} && exec {shlex.join(command)}"

    @staticmethod
    def _remaining(deadline):
        remaining = (deadline-time.perf_counter_ns())/1e9
        if remaining <= 0.:
            raise TimeoutError("HIL reply deadline exceeded")
        return remaining

    def exchange(self, request, deadline):
        child = self.child
        if child is None:
            raise ConnectionError("HIL worker is disconnected")
        payload = frame_bytes(request)
        sent = 0
        while sent < len(payload):
            if not select.select([], [child.stdin], [], self._remaining(deadline))[1]:
                raise TimeoutError("HIL request could not be written before deadline")
            sent += os.write(child.stdin.fileno(), payload[sent:])
        while b"\n" not in self.buffer:
            if len(self.buffer) >= MAX_LINE:
                raise ValueError("HIL response exceeds frame size")
            if not select.select([child.stdout], [], [], self._remaining(deadline))[0]:
                raise TimeoutError("HIL reply deadline exceeded")
            chunk = os.read(child.stdout.fileno(), MAX_LINE)
            if not chunk:
                raise ConnectionError("HIL worker closed its stream")
            self.buffer += chunk
        self._remaining(deadline)
        line, self.buffer = self.buffer.split(b"\n", 1)
        reply = decode(line+b"\n")
        if reply.get("type") == "error":
            raise ValueError(f"HIL worker rejected the request: {reply.get('reason', '')}")
        if reply.get("session") != request["session"] or reply.get("seq") != request["seq"]:
            raise ValueError("HIL response session or sequence mismatch")
        return reply

    def close_worker(self):
        if self.child is not None:
            child, self.child = self.child, None
            child.stdin.close()
            try:
                child.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            child.stdout.close()

    def close(self):
        self.close_worker()
        if self.connected_here:
            self.connected_here = False
            try:
                subprocess.run((*ADB, "disconnect", self.device), capture_output=True, timeout=4)
            except (OSError, subprocess.SubprocessError):
                pass
