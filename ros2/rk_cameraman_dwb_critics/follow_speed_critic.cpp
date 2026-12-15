#include <cmath>
#include <mutex>

#include "dwb_core/trajectory_critic.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rk_cameraman_dwb_critics
{

class FollowSpeedCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    const auto node = node_.lock();
    max_speed_ = node->get_parameter(dwb_plugin_name_ + ".max_vel_x").as_double();
    subscription_ = node->create_subscription<nav2_msgs::msg::SpeedLimit>(
      "navigation/controller_speed_limit", 1,
      [this](const nav2_msgs::msg::SpeedLimit::SharedPtr limit) {
        const std::lock_guard<std::mutex> lock(mutex_);
        limit_ = *limit;
      });
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D &) override
  {
    const auto node = node_.lock();
    target_speed_ = 0.0;
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto now = node->now();
    const auto age = (now - rclcpp::Time(limit_.header.stamp, now.get_clock_type())).seconds();
    if (age >= 0.0 && age <= .60 && limit_.header.frame_id == "odom" && limit_.percentage &&
      limit_.speed_limit > 0.0 && limit_.speed_limit <= 100.0)
    {
      // 沿用 DWB 已接收的协商上限，普通代价项仍决定贴线与绕行。
      target_speed_ = max_speed_ * limit_.speed_limit / 100.0;
    }
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    return target_speed_ > 0.0 ? std::abs(target_speed_ - trajectory.velocity.x) : 0.0;
  }

private:
  double max_speed_{0.0};
  double target_speed_{0.0};
  std::mutex mutex_;
  nav2_msgs::msg::SpeedLimit limit_;
  rclcpp::Subscription<nav2_msgs::msg::SpeedLimit>::SharedPtr subscription_;
};

}  // namespace rk_cameraman_dwb_critics

PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::FollowSpeedCritic, dwb_core::TrajectoryCritic)
