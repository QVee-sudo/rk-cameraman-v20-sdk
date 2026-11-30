"""Drive a short waypoint route from a separate application using odometry."""
import json
import math

from rk_cameraman_sim import MotionCommand, Simulation


def track_waypoint(sim, goal):
    for _ in range(12*sim.control_hz):
        pose = sim.observation.odometry
        dx, dy = goal[0]-pose.x_m, goal[1]-pose.y_m
        distance = math.hypot(dx, dy)
        if distance <= .055:
            return distance
        bearing = math.remainder(math.atan2(dy, dx)-pose.yaw_rad, math.tau)
        speed = min(.20, .85*distance)*max(0., math.cos(bearing))
        yaw_rate = max(-.55, min(.55, 2.*bearing))
        if sim.step(MotionCommand(speed, yaw_rate)).guards:
            raise RuntimeError("The backend reported a motor guard")
    raise RuntimeError(f"Waypoint {goal} was not reached")


def main():
    waypoints = ((.55, 0.), (.92, .19), (1.28, .19))
    with Simulation() as sim:
        errors = [track_waypoint(sim, goal) for goal in waypoints]
        sim.stop()
        for _ in range(3*sim.control_hz):
            observed = sim.step()
        final = observed.odometry
        goal_error = math.hypot(final.x_m-waypoints[-1][0], final.y_m-waypoints[-1][1])
        if goal_error > .08 or abs(final.forward_speed_m_s) > .025:
            raise RuntimeError("Final waypoint or stop is outside tolerance")
        print(json.dumps({"passed": True, "waypoint_errors_m": errors, "final_error_m": goal_error,
                          "final_speed_m_s": final.forward_speed_m_s, "time_s": sim.time_s}, indent=2))


if __name__ == "__main__":
    main()
