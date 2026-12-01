"""Subprocess transport shared by loopback and ADB HIL workers."""
import os
import select
import subprocess
import sys
import time
from urllib.parse import urlsplit

from .wire import MAX_LINE, decode, frame_bytes


BUNDLE = "/data/local/tmp/rk-v20-hil/current"
WORKER = "rk_cameraman_sim.hil.worker"
ADB = ("adb", "-H", "127.0.0.1", "-P", "5037")


def adb_device(endpoint):
    url = urlsplit(endpoint)
    if (url.scheme != "adb" or url.username or not url.hostname or url.path or url.query or url.fragment
            or not url.port or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-" for c in url.hostname)):
        raise ValueError("Use --hil adb://HOST:PORT or --hil loopback")
    return f"{url.hostname}:{url.port}"


class Link:
    """Own a worker process and exchange bounded frames over its pipes."""

    def __init__(self, endpoint):
        self.device = None if endpoint == "loopback" else adb_device(endpoint)
        self.connected_here = False
        self.child = None
        self.buffer = b""

    def open(self):
        if self.child is not None:
            return
        if self.device is None:
            command = [sys.executable, "-B", "-u", "-m", WORKER]
        else:
            command = self._board_command()
        self.child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self.buffer = b""
        os.set_blocking(self.child.stdin.fileno(), False)
        os.set_blocking(self.child.stdout.fileno(), False)

    def _board_command(self):
        device = self.device
        state = subprocess.run((*ADB, "-s", device, "get-state"), capture_output=True, text=True, timeout=5)
        if state.stdout.strip() != "device":
            reply = subprocess.run((*ADB, "connect", device), capture_output=True, text=True, timeout=8)
            self.connected_here = reply.stdout.startswith(f"connected to {device}")
            if not self.connected_here and not reply.stdout.startswith(f"already connected to {device}"):
                detail = reply.stdout.strip() or reply.stderr.strip()
                raise ConnectionError(f"ADB could not connect to {device}: {detail}")

        affinity = ""
        cpu = os.environ.get("RK_V20_HIL_CPU")
        if cpu is not None:
            if not cpu.isascii() or not cpu.isdecimal():
                raise ValueError("RK_V20_HIL_CPU must be one numeric board CPU index")
            affinity = f"taskset -c {cpu} "
        remote = (f"cd {BUNDLE} && exec {affinity}env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "
                  f"PYTHONPATH={BUNDLE}/src:{BUNDLE}/site python3 -B -u -m {WORKER}")
        return [*ADB, "-s", device, "shell", "-T", remote]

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
