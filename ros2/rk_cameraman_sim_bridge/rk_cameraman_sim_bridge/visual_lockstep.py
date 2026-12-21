"""Receipt barrier used only by scripted functional simulations.

Keep the receiver separate from SimulationNode. Polling the simulation's own
subscriptions while waiting could consume commands without advancing physics.
"""
from time import monotonic_ns, sleep

from rk_cameraman_follow.vision_flow import Flow, FrameGate, TOPIC, functional


WATCHDOG_NS = 8_000_000_000
TERMINAL = ("rate", "done", "reject")


def horizon_ns(session, seconds):
    if not functional(session):
        raise ValueError("missing functional simulation session")
    if not seconds.isascii() or not seconds.isdecimal() or int(seconds) <= 0:
        raise ValueError("lockstep_seconds must be a positive integer")
    return int(seconds) * 1_000_000_000


def complete(gate, poll, stopping, now=monotonic_ns):
    """Leave the gate closed on timeout, shutdown or a conflicting receipt."""
    if not gate.pending:
        raise RuntimeError("no in-flight exposure")
    start = now()
    while True:
        elapsed = now() - start
        if elapsed >= WATCHDOG_NS:
            return "timeout", elapsed
        if gate.result in TERMINAL:
            gate.pending = False
            return gate.result, elapsed
        if gate.result:
            return "invalid", elapsed
        if stopping():
            return "shutdown", elapsed
        poll(min(.04, (WATCHDOG_NS - elapsed) / 1e9))


class ExposureBarrier:
    def __init__(self, bridge, session, stopping):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from std_msgs.msg import String

        self.stopping = stopping
        self.now = lambda: round(bridge.sim.time_s * 1e9)
        self.flow = Flow("SIM", session)
        if not self.flow.lockstep:
            raise RuntimeError("missing functional simulation session")
        self.gate = FrameGate(session)
        self.receiver = Node("simulation_visual_receipt", use_global_arguments=False,
                             enable_rosout=False, start_parameter_services=False)
        self.executor = SingleThreadedExecutor()
        try:
            self.executor.add_node(self.receiver)
            self.receiver.create_subscription(String, TOPIC, self.receive, 8)
            self.connect(bridge)
        except BaseException:
            self.close()
            raise

    def receive(self, msg):
        if not self.gate.receive(msg.data):
            self.flow.write("ignored_ack", self.gate.stamp, self.now())

    def connect(self, bridge):
        # A monitor alone must not satisfy discovery of the actual consumers.
        publishers = (bridge.clock_pub, bridge.odom_pub, bridge.valid_pub, bridge.gimbal_image,
                      bridge.gimbal_info, bridge.gimbal_joints)

        def reader(topic, node):
            return any(e.node_name == node for e in bridge.get_subscriptions_info_by_topic(topic))

        def writer(topic, node):
            return any(e.node_name == node for e in bridge.get_publishers_info_by_topic(topic))

        started = monotonic_ns()
        stable = previous = None
        while True:
            missing = [p.topic_name for p in publishers if not p.get_subscription_count()
                       or not reader(p.topic_name, "follow_bridge")]
            if not reader("/tf", "follow_bridge"):
                missing.append("bridge_tf")
            if not (reader("/clock", "follow_planner") and reader("/follow/capture", "follow_planner")
                    and writer("/follow/capture", "follow_bridge")):
                missing.append("planner_capture_clock")
            if not (writer(TOPIC, "follow_planner") and self.receiver.count_publishers(TOPIC)):
                missing.append("planner_ack")
            current = monotonic_ns()
            if missing != previous:
                self.flow.write("discovery", 0, 0, missing=missing, elapsed_ns=current-started)
                previous = missing
            if self.stopping() or current - started >= WATCHDOG_NS:
                raise RuntimeError(f"initial graph handshake failed: {missing}")
            if missing:
                stable = None
            elif stable is None:
                stable = current
            elif current - stable >= 300_000_000:
                self.flow.write("connected", 0, 0, wait_ns=current-started, stable_ns=current-stable)
                return
            sleep(.025)

    def wait(self, source_ns):
        clock = self.now()
        self.flow.write("published", source_ns, clock)
        if clock != source_ns:
            raise RuntimeError("exposure does not match physics")
        self.gate.arm(source_ns)
        result, elapsed = complete(self.gate,
                                   lambda sec: self.executor.spin_once(timeout_sec=sec), self.stopping)
        clock = self.now()
        self.flow.write("gate", source_ns, clock, result=result, wait_ns=elapsed)
        if clock != source_ns or result not in TERMINAL:
            raise RuntimeError(f"lockstep failure: {result} at {source_ns}")

    def finish(self, horizon):
        if (self.stopping() or self.now() != horizon or self.gate.pending
                or self.gate.stamp != horizon or self.gate.result not in TERMINAL):
            raise RuntimeError("simulation horizon reached without the final receipt")
        self.flow.write("settled", horizon, horizon, result=self.gate.result)

    def close(self):
        if self.gate.pending:
            self.flow.write("end_pending", self.gate.stamp, self.now())
        self.executor.shutdown(timeout_sec=.1)
        self.receiver.destroy_node()
        self.flow.close()
