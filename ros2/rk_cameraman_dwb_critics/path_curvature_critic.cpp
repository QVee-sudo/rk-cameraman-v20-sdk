#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rk_cameraman_dwb_critics
{

struct PathPoint
{
  double x;
  double y;
  double distance;
};

namespace
{

constexpr double min_path_span_m = 0.20;
constexpr double path_span_m = 0.70;
constexpr double heading_gain_s_inv = 1.20;
constexpr double max_heading_correction_rad_s = 0.45;
constexpr double tau = 6.2831853071795864769;

PathPoint interpolate(const std::vector<PathPoint> & points, double distance)
{
  const auto next = std::lower_bound(
    points.begin(), points.end(), distance,
    [](const PathPoint & point, double position) {return point.distance < position;});
  if (next == points.begin()) {
    return points.front();
  }
  if (next == points.end()) {
    return points.back();
  }
  const auto & previous = *(next - 1);
  const auto fraction = (distance - previous.distance) / (next->distance - previous.distance);
  return {
    previous.x + fraction * (next->x - previous.x),
    previous.y + fraction * (next->y - previous.y), distance};
}

}  // namespace

class PathCurvatureCritic : public dwb_core::TrajectoryCritic
{
public:
  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D & path) override
  {
    curvature_ = 0.0;
    heading_correction_ = 0.0;
    ready_ = false;
    if (path.poses.size() < 2) {
      return true;
    }
    points_.clear();
    points_.push_back({path.poses.front().x, path.poses.front().y, 0.0});
    double nearest_distance_sq = std::numeric_limits<double>::infinity();
    double projection_distance = 0.0;
    for (const auto & point : path.poses) {
      const auto & previous = points_.back();
      const auto dx = point.x - previous.x;
      const auto dy = point.y - previous.y;
      const auto length = std::hypot(dx, dy);
      if (length < 1e-5) {
        continue;
      }
      const auto offset_x = pose.x - previous.x;
      const auto offset_y = pose.y - previous.y;
      const auto fraction = std::clamp((offset_x * dx + offset_y * dy) / (length * length), 0.0, 1.0);
      const auto distance_x = offset_x - fraction * dx;
      const auto distance_y = offset_y - fraction * dy;
      const auto distance_sq = distance_x * distance_x + distance_y * distance_y;
      if (distance_sq < nearest_distance_sq) {
        nearest_distance_sq = distance_sq;
        projection_distance = previous.distance + fraction * length;
      }
      points_.push_back({point.x, point.y, previous.distance + length});
    }
    const double length = points_.back().distance;
    if (length < min_path_span_m) {
      return true;
    }

    // 对最近投影点附近的一小段路径估计切向和有符号曲率。
    const auto span = std::min(path_span_m, length);
    const auto from = std::clamp(projection_distance - span * 0.5, 0.0, length - span);
    const auto a = interpolate(points_, from);
    const auto b = interpolate(points_, from + span * 0.5);
    const auto c = interpolate(points_, from + span);
    const auto ux = b.x - a.x;
    const auto uy = b.y - a.y;
    const auto vx = c.x - b.x;
    const auto vy = c.y - b.y;
    const auto denominator = std::hypot(ux, uy) * std::hypot(vx, vy) * std::hypot(c.x - a.x, c.y - a.y);
    if (denominator < 1e-6) {
      return true;
    }
    curvature_ = 2.0 * (ux * vy - uy * vx) / denominator;
    const auto tangent = std::atan2(uy, ux) + curvature_ * (projection_distance - from - span * 0.25);
    const auto error = std::remainder(tangent - pose.theta, tau);
    heading_correction_ = std::clamp(
      heading_gain_s_inv * error, -max_heading_correction_rad_s, max_heading_correction_rad_s);
    ready_ = true;
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    if (!ready_) {
      return 0.0;
    }
    const auto target_yaw_rate = trajectory.velocity.x * curvature_ + heading_correction_;
    return std::abs(trajectory.velocity.theta - target_yaw_rate);
  }

private:
  std::vector<PathPoint> points_;
  double curvature_{0.0};
  double heading_correction_{0.0};
  bool ready_{false};
};

}  // namespace rk_cameraman_dwb_critics

PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::PathCurvatureCritic, dwb_core::TrajectoryCritic)
