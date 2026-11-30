"""Command-line launchers for the installed SDK."""
import argparse
import json
import math
from dataclasses import asdict

from .session import Simulation
from .types import MotionCommand


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="flat", help="flat, track, follow_room or a V20 MJCF path")
    parser.add_argument("--feedback", default="sensor", choices=("sensor", "oracle"))
    parser.add_argument("--braking", default="standard", choices=("standard", "assisted"),
                        help="Use assisted braking on the rated track")
    parser.add_argument("--recovery", default="off", choices=("off", "experimental"),
                        help="Enable experimental fall recovery with sensor feedback")
    parser.add_argument("--hil", help="Compute control on an installed worker at adb://HOST:PORT or loopback")
    parser.add_argument("--hil-clock", default="lockstep", choices=("lockstep", "realtime"),
                        help="Pace Headless HIL against the 120 Hz wall clock")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=float, help="Simulated seconds in Headless, wall seconds in GUI")
    parser.add_argument("--speed", type=float, help="Headless forward speed or GUI speed cap in m/s")
    parser.add_argument("--yaw-rate", default=0., type=float, help="Headless left turn rate in rad/s")
    parser.add_argument("--rgbd", action="store_true", help="Read a first-person RGB-D frame at the end")
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be positive and finite")
    if args.speed is not None and (not math.isfinite(args.speed) or (not args.headless and args.speed < 0)):
        parser.error("--speed must be finite and nonnegative in GUI mode")
    if args.braking == "assisted" and args.world != "track":
        parser.error("--braking assisted requires --world track")
    if args.recovery == "experimental" and (args.feedback != "sensor" or args.braking != "standard"):
        parser.error("experimental recovery requires sensor feedback and standard braking")
    if args.hil and args.feedback != "sensor":
        parser.error("HIL requires sensor feedback")
    if args.hil_clock == "realtime" and not (args.hil and args.headless):
        parser.error("--hil-clock realtime requires --hil and --headless")
    with Simulation(args.world, feedback=args.feedback, braking=args.braking, recovery=args.recovery,
                    hil=args.hil, hil_clock=args.hil_clock) as sim:
        if not args.headless:
            from .viewer import show
            show(sim, args.seconds, speed_m_s=args.speed if args.speed is not None else .2)
            return
        command = MotionCommand(args.speed or 0., args.yaw_rate)
        ticks = max(1, round((args.seconds or 5.)*sim.control_hz))
        for _ in range(ticks):
            observation = sim.step(command)
            if args.hil and sim.recovery_phase == "paused":
                break
        result = {"time_s": observation.time_s, "odometry": asdict(observation.odometry),
                  "physics_hz": sim.physics_hz, "control_hz": sim.control_hz, "guards": observation.guards}
        if args.recovery == "experimental":
            result.update(odometry_valid=observation.odometry_valid, recovery_phase=sim.recovery_phase,
                          recovery_reason=sim.recovery_reason)
        if args.hil:
            result.update(time_s=sim.time_s, observation_time_s=observation.time_s, hil=sim.hil_status)
        if args.rgbd:
            frame = sim.read_rgbd()
            if frame is None:
                raise RuntimeError("This world has no follow_rgbd camera")
            result["rgbd"] = {"time_s": frame.time_s, "rgb_shape": frame.rgb.shape, "depth_shape": frame.depth_m.shape}
        print(json.dumps(result, indent=2))
        if args.hil and sim.hil_status["fault"] is not None:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
