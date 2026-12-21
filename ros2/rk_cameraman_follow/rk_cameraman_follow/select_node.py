"""单人仿真选人入口。一次触发只允许从新图开始，目标仍由原模型关联。"""

import argparse
import json
from pathlib import Path
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger

from .follow_node import FollowPlanner
from .reference_policy import observation_fresh
from .subject_node import SubjectFollowPlanner
from .wire import nanos


class SelectOnce:
    """和取帧、恢复回调共用节点默认互斥回调组。"""

    def __init__(self, args):
        warmup = {}
        if args.planner == "subject":
            import sys

            loaded = "scipy.spatial.transform" in sys.modules
            start = time.monotonic_ns()
            from scipy.spatial.transform import Rotation
            imported = time.monotonic_ns()
            matrix = Rotation.from_quat((0., 0., 0., 1.)).as_matrix()
            computed = time.monotonic_ns()
            if matrix.tolist() != [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]:
                raise RuntimeError("Rotation warmup failed identity check")
            warmup = dict(rotation_already_loaded=loaded, rotation_import_ns=imported - start,
                          rotation_compute_ns=computed - imported)

        super().__init__(args)
        self._planner = args.planner
        self._selected_steady_ns = None
        self.create_service(Trigger, "/follow/select_once", self.select_once)
        self._record("ready", time.monotonic_ns(), **warmup)
        (self.out / "select.ready").touch(exist_ok=False)

    def _record(self, event, steady_ns, **fields):
        row = dict(event=event, planner=self._planner, sim_ns=self.sim, steady_ns=steady_ns, **fields)
        line = json.dumps(row, separators=(",", ":"))
        with (self.out / "SELECT.jsonl").open("x" if event == "ready" else "a") as log:
            log.write(line + "\n")
        return line

    def select_once(self, request, response):
        now = time.monotonic_ns()
        if self.stopped:
            reason = "stopped"
        elif self._selected_steady_ns is not None:
            reason = "already_selected"
        elif self.sim <= 0:
            reason = "not_ready"
        elif self.recovery_phase != "drive":
            reason = "not_driving"
        else:
            # capture_barrier 同时约束 RGB 和机身深度。保留更晚的恢复屏障。
            self.capture_barrier = max(self.capture_barrier, self.sim)
            self.previous_model_accepted = False
            self.pending = self.state = None
            if hasattr(self, "depth_input"):
                self.depth_input.cache.clear()
                self._pending_pair = self._active_pair = None
            self._selected_steady_ns = now
            reason = "single_person"

        response.success = reason == "single_person"
        response.message = self._record("request", now, accepted=response.success, reason=reason)
        return response

    def capture(self, m):
        # captured_steady_ns 是桥接节点接到原 RGB 的时刻，不能用本回调到达时间替代。
        if self._selected_steady_ns is None or m.captured_steady_ns <= self._selected_steady_ns:
            self.flow_event("receive", m)
            self.flow_event("reject", m, reason="before_selection")
            return
        if self.model_index == 0 and not observation_fresh(
            self.cfg, self.sim - nanos(m.header.stamp), time.monotonic_ns() - m.captured_steady_ns
        ):
            self.flow_event("receive", m)
            self.flow_event("reject", m, reason="first_frame_time")
            return
        super().capture(m)

    def start(self, m):
        index = self.model_index
        super().start(m)
        if index == 0:
            self._record(
                "first_capture", time.monotonic_ns(), index=index, capture_id=m.capture_id,
                source_sim_ns=nanos(m.header.stamp), source_steady_ns=m.captured_steady_ns,
            )


class SelectFollowPlanner(SelectOnce, FollowPlanner):
    pass


class SelectSubjectPlanner(SelectOnce, SubjectFollowPlanner):
    pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--planner", choices=("2d", "subject"), required=True)
    for key in ("config", "context", "out"):
        parser.add_argument("--" + key, type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    planner = SelectFollowPlanner if args.planner == "2d" else SelectSubjectPlanner
    node = planner(args)
    done = False

    def stop(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        node.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
