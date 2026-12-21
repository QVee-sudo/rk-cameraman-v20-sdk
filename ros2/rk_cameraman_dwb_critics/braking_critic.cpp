#include "empty_region.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "dwb_core/exceptions.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rk_cameraman_dwb_critics
{

class BrakingCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    const auto node = node_.lock();
    const auto prefix = dwb_plugin_name_ + "." + name_ + ".";
    speeds_ = node->declare_parameter(prefix + "speeds_m_s", std::vector<double>{});
    distances_ = node->declare_parameter(prefix + "distances_m", std::vector<double>{});
    preview_s_ = node->declare_parameter(prefix + "preview_s", 0.15);
    if (speeds_.size() < 2 || speeds_.size() != distances_.size() ||
      speeds_.front() != 0.0 || !std::isfinite(preview_s_) || preview_s_ < 0.0)
    {
      throw std::invalid_argument("制动标定必须从 0 m/s 开始，且速度与距离一一对应");
    }
    for (std::size_t index = 0; index < speeds_.size(); ++index) {
      if (!std::isfinite(speeds_[index]) || !std::isfinite(distances_[index]) ||
        distances_[index] <= 0.0 ||
        (index > 0 && (speeds_[index] <= speeds_[index - 1] ||
        distances_[index] <= distances_[index - 1])))
      {
        throw std::invalid_argument("制动标定速度和距离必须严格递增");
      }
    }
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & velocity,
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D &) override
  {
    pose_ = pose;
    measured_speed_ = std::hypot(velocity.x, velocity.y);
    costmap_ = costmap_ros_->getCostmap();
    half_width_ = 0.0;
    for (const auto & point : costmap_ros_->getRobotFootprint()) {
      half_width_ = std::max(half_width_, std::abs(point.y));
    }
    prepared_ = half_width_ > 0.0 && costmap_ != nullptr &&
      std::isfinite(measured_speed_) && costmap_->getResolution() > 0.0;
    if (prepared_) {
      region_.build(costmap_, half_width_, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
    residual_motion_blocked_ = prepared_ && hitsObstacleWhileBraking(velocity);
    if (prepared_ && !residual_motion_blocked_) {
      cacheObstacles();
    }
    return prepared_;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    const double speed = trajectory.velocity.x;
    const bool stop = std::abs(speed) <= 1e-6 && std::abs(trajectory.velocity.theta) <= 1e-6;
    if (stop) {
      return 0.0;
    }
    if (!prepared_ || residual_motion_blocked_ || !std::isfinite(speed)) {
      throw dwb_core::IllegalTrajectoryException(name_, "Current velocity requires braking");
    }
    if (speed <= 0.02) {
      return previewCost(trajectory);  // 转向时仍可能有纵向余速。
    }
    // 对加速或维持速度的候选多留一段前视，提前选择减速候选。
    // 已经请求减速时，实速对应的制动距离仍是下限。
    const double required = std::max(
      stopDistance(measured_speed_), stopDistance(speed) + preview_s_ * speed);
    const double step = costmap_->getResolution() * 0.5;
    double traversed = 0.0;
    double sample = std::min(0.23, required);
    auto previous = pose_;
    for (const auto & point : trajectory.poses) {
      const auto length = std::hypot(point.x - previous.x, point.y - previous.y);
      while (length > 1e-8 && sample <= traversed + length) {
        const double fraction = (sample - traversed) / length;
        requireClear(
          previous.x + fraction * (point.x - previous.x),
          previous.y + fraction * (point.y - previous.y), point.theta);
        if (sample >= required) {
          return previewCost(trajectory);
        }
        sample = std::min(sample + step, required);
      }
      traversed += length;
      previous = point;
    }
    // 制动距离可能超过跟踪时域。用末端切向延伸，表示制动中偏航先减弱。
    const double forward_x = std::cos(previous.theta);
    const double forward_y = std::sin(previous.theta);
    while (true) {
      const double tail = sample - traversed;
      requireClear(previous.x + tail * forward_x, previous.y + tail * forward_y, previous.theta);
      if (sample >= required) {
        return previewCost(trajectory);
      }
      sample = std::min(sample + step, required);
    }
  }

private:
  friend class BrakingCriticTest;

  // 只为前视评分缓存本拍实测占用格。当前余速、实际候选的硬检查仍逐格执行。
  void cacheObstacles()
  {
    obstacles_.clear();
    const auto nx = costmap_->getSizeInCellsX();
    const auto ny = costmap_->getSizeInCellsY();
    const auto * cells = costmap_->getCharMap();
    for (unsigned int y = 0; y < ny; ++y) {
      for (unsigned int x = 0; x < nx; ++x) {
        if (cells[y * nx + x] == nav2_costmap_2d::LETHAL_OBSTACLE) {
          Obstacle point;
          costmap_->mapToWorld(x, y, point.x, point.y);
          obstacles_.push_back(point);
        }
      }
    }
  }

  // 假设在预测位姿收到双零，底盘会很快收回偏航。用直线停车带评估风险，
  // 越接近占用格风险越高。同一时刻取最严重的一格，避免随障碍面积重复计分。
  double stoppingRisk(double x, double y, double heading, double speed) const
  {
    const double dx = std::cos(heading), dy = std::sin(heading);
    const double res = costmap_->getResolution();
    const double reach = stopDistance(speed) + preview_s_ * speed;
    const double width = half_width_ + res;
    double risk = 0.0;
    for (const auto & cell : obstacles_) {
      const double rx = cell.x - x, ry = cell.y - y;
      const double along = dx * rx + dy * ry;
      if (along < 0.23 || along >= reach) {
        continue;
      }
      const double side = std::abs(dx * ry - dy * rx);
      const double margin = std::min((width - side) / res, (reach - along) / width);
      risk = std::max(risk, margin);
      if (risk >= 1.0) {
        return 1.0;
      }
    }
    return risk;
  }

  double previewCost(const dwb_msgs::msg::Trajectory2D & trajectory) const
  {
    // Humble 可能额外附带一个末端位姿，仅使用有对应时刻的前缀。
    const auto n = std::min(trajectory.time_offsets.size(), trajectory.poses.size());
    if (obstacles_.empty() || n < 2) {
      return 0.0;
    }
    // DWB 的点距近似固定但时间间隔不同。由含加减速约束的预测位姿求速，
    // 在相同的未来时刻比较各候选。风险只参与排序，不触发停车。
    constexpr double step_s = 0.15;
    // 让预警总分保持在偏离引导路径约一米的量级，避免为远端风险改道。
    constexpr double horizon_s = 0.80;
    constexpr double weight = 6.0;
    double sample = 0.20;
    double cost = 0.0;
    for (size_t i = 1; i < n && sample <= horizon_s + 1e-6; ++i) {
      const double t = rclcpp::Duration(trajectory.time_offsets[i]).seconds();
      if (t < sample) {
        continue;
      }
      const double t0 = rclcpp::Duration(trajectory.time_offsets[i - 1]).seconds();
      if (t0 >= t) {
        continue;
      }
      const auto & a = trajectory.poses[i - 1];
      const auto & b = trajectory.poses[i];
      const double speed = std::hypot(b.x - a.x, b.y - a.y) / (t - t0);
      while (sample <= t && sample <= horizon_s + 1e-6) {
        const double u = (sample - t0) / (t - t0);
        const double heading = a.theta + u * std::remainder(b.theta - a.theta, 2.0 * M_PI);
        cost += stoppingRisk(a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), heading, speed);
        sample += step_s;
      }
    }
    return weight * cost;
  }

  double stopDistance(double speed) const
  {
    const auto next = std::upper_bound(speeds_.begin(), speeds_.end(), speed);
    const auto upper = std::min<std::size_t>(next - speeds_.begin(), speeds_.size() - 1);
    const auto lower = upper - 1;
    return distances_[lower] + (distances_[upper] - distances_[lower]) *
           (speed - speeds_[lower]) / (speeds_[upper] - speeds_[lower]);
  }

  bool hitsObstacleWhileBraking(const nav_2d_msgs::msg::Twist2D & velocity) const
  {
    if (measured_speed_ <= .25) {
      return false;
    }
    // 请求新转向后底盘仍会沿当前速度方向运动，先检查这一段实速制动轨迹。
    // 未知格由候选扫掠负责，这里只处理点云已经确认的障碍。
    const double yaw = pose_.theta + std::atan2(velocity.y, velocity.x);
    const double reach = stopDistance(measured_speed_);
    const double step = costmap_->getResolution() * 0.5;
    const double dx = std::cos(yaw);
    const double dy = std::sin(yaw);
    for (double along = 0.23; along <= reach; along += step) {
      if (!crossSectionIsClear(pose_.x + along * dx, pose_.y + along * dy, yaw, false)) {
        return true;
      }
    }
    return !crossSectionIsClear(pose_.x + reach * dx, pose_.y + reach * dy, yaw, false);
  }

  void requireClear(double x, double y, double yaw) const
  {
    if (!crossSectionIsClear(x, y, yaw, true)) {
      throw dwb_core::IllegalTrajectoryException(name_, "Insufficient observed braking distance");
    }
  }

  bool crossSectionIsClear(double x, double y, double yaw, bool require_observed) const
  {
    // 只有整个包络内没有致命障碍和未知格时才跳过逐点检查。
    unsigned cx, cy;
    if (costmap_->worldToMap(x, y, cx, cy) && region_.empty(cx, cy)) {
      return true;
    }
    const double lateral_x = -std::sin(yaw);
    const double lateral_y = std::cos(yaw);
    const auto steps = static_cast<int>(std::ceil(2.0 * half_width_ / costmap_->getResolution()));
    for (int index = -steps; index <= steps; ++index) {
      const double offset = half_width_ * index / steps;
      unsigned int mx;
      unsigned int my;
      if (!costmap_->worldToMap(x + offset * lateral_x, y + offset * lateral_y, mx, my)) {
        if (require_observed) {
          return false;
        }
        continue;
      }
      const auto cost = costmap_->getCost(mx, my);
      if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
        (require_observed && cost == nav2_costmap_2d::NO_INFORMATION))
      {
        return false;
      }
    }
    return true;
  }

  struct Obstacle {double x, y;};
  std::vector<Obstacle> obstacles_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  EmptyRegion region_;
  bool prepared_{false};
  bool residual_motion_blocked_{false};
  geometry_msgs::msg::Pose2D pose_;
  double measured_speed_{0.0};
  double half_width_{0.0};
  double preview_s_{0.0};
  std::vector<double> speeds_;
  std::vector<double> distances_;
};

}  // namespace rk_cameraman_dwb_critics

PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::BrakingCritic, dwb_core::TrajectoryCritic)
