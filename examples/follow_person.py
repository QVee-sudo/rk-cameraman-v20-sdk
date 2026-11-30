"""Follow the room's ideal visible-person observation using the public SDK."""
import argparse
import json
import math

from rk_cameraman_sim import MotionCommand, Simulation, TargetObservation


DESIRED_DISTANCE_M = 1.20
LOSS_FROM_S, LOSS_TO_S = 10.5, 12.5


def follow(target: TargetObservation | None) -> MotionCommand:
    if target is None:
        return MotionCommand()
    distance = math.hypot(target.forward_m, target.left_m)
    bearing = math.atan2(target.left_m, target.forward_m)
    speed = min(.32, max(0., 1.1*(distance-DESIRED_DISTANCE_M))) * max(0., math.cos(bearing))
    return MotionCommand(speed, max(-.75, min(.75, 2.*bearing)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--loss", action="store_true", help="Withhold target observations from 10.5 to 12.5 sim seconds")
    args = parser.parse_args()

    errors, terminal_speed = [], []
    clearance, collisions, guard_ticks = math.inf, 0, 0
    observed_count = stop_samples = 0
    lost_at_stop = None
    with Simulation(world="follow_room") as sim:
        for _ in range(19*sim.control_hz):
            lost = args.loss and LOSS_FROM_S <= sim.time_s < LOSS_TO_S
            target = None if lost else sim.ideal_target()
            observed_count += int(target is not None)
            control = follow(target)
            if lost and (control.speed_m_s or control.yaw_rate_rad_s):
                raise RuntimeError("The application sent a motion command in the observation gap")
            observation = sim.step(control)

            truth = sim.truth()
            x, y, _ = truth.axle_world_m
            error = math.hypot(x-truth.person.x_m, y-truth.person.y_m)-DESIRED_DISTANCE_M
            errors.append(error)
            clearance = min(clearance, truth.person_clearance_m)
            collisions += int(bool(truth.person_contacts or truth.room_contacts))
            guard_ticks += int(bool(observation.guards))
            if sim.time_s > 18.:
                terminal_speed.append(truth.axle_forward_speed_m_s)
            if lost:
                stop_samples = stop_samples+1 if abs(truth.axle_forward_speed_m_s) < .035 else 0
                if stop_samples == round(.25*sim.control_hz) and lost_at_stop is None:
                    lost_at_stop = sim.time_s-LOSS_FROM_S-(stop_samples-1)/sim.control_hz

    rms_error = math.sqrt(sum(value*value for value in errors)/len(errors))
    final_mean = sum(errors[-120:])/120
    terminal_rms = math.sqrt(sum(value*value for value in terminal_speed)/len(terminal_speed))
    passed = (rms_error <= (.35 if args.loss else .24)
              and abs(final_mean) <= .12 and clearance >= .35 and not collisions and not guard_ticks
              and terminal_rms <= .035 and (not args.loss or lost_at_stop is not None and lost_at_stop <= 1.6))
    report = dict(passed=passed, distance_rmse_m=rms_error, final_mean_distance_error_m=final_mean,
                  min_clearance_m=clearance, collision_ticks=collisions, guard_ticks=guard_ticks,
                  observation_rate=observed_count/len(errors), stop_after_loss_s=lost_at_stop,
                  terminal_speed_rms_m_s=terminal_rms)
    print(json.dumps(report, indent=2))
    if not passed:
        raise SystemExit("Follow demo did not pass its motion checks")


if __name__ == "__main__":
    main()
