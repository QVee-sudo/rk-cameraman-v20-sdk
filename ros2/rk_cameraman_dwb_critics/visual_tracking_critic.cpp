#include <mutex>
#include "visual_penalty.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rk_cameraman_interfaces/msg/visual_bearing.hpp"

namespace rk_cameraman_dwb_critics
{
class VisualTrackingCritic : public dwb_core::TrajectoryCritic
{
  using Observation = rk_cameraman_interfaces::msg::VisualBearing;

public:
  void onInit() override
  {
    const auto node = node_.lock();
    sub_ = node->create_subscription<Observation>("follow/bearing", 1,
      [this](Observation::ConstSharedPtr obs) {
        const std::lock_guard<std::mutex> guard(mutex_);
        last_ = obs;
      });
  }

  bool prepare(const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & velocity,
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D &) override
  {
    // 每个规划周期只快照一次，避免同一批候选使用不同的图像。
    const std::lock_guard<std::mutex> guard(mutex_);
    active_ = false;
    if (!last_ || !last_->valid || last_->header.frame_id != "odom") {
      return true;
    }
    const auto & s = *last_;
    const auto age = (node_.lock()->now()-rclcpp::Time(s.header.stamp)).seconds();
    yaw_ = pose.theta;
    rate_ = velocity.theta;
    sight_ = {std::remainder(s.sight_yaw_rad-yaw_+age*s.sight_rate_rad_s, 2.*M_PI),
      s.sight_rate_rad_s, s.gimbal_yaw_rad, s.gimbal_limit_rad, s.gimbal_slew_rad_s, s.frame_margin_rad};
    active_ = sight_.usable(age);
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override
  {
    if (!active_) {return 0.;}
    // 在 0.45 s 处对 DWB 的预测航向插值，保留加速度约束与跨 ±π 的方向。
    constexpr double horizon = .45;
    double previous = yaw_, elapsed = 0.;
    const auto n = std::min(traj.poses.size(), traj.time_offsets.size());
    for (size_t i=0; i<n; ++i) {
      const double t = rclcpp::Duration(traj.time_offsets[i]).seconds();
      if (t >= horizon && t > elapsed) {
        const double delta = std::remainder(traj.poses[i].theta-previous, 2.*M_PI);
        previous += delta * (horizon-elapsed)/(t-elapsed);
        elapsed = horizon;
        break;
      }
      previous = traj.poses[i].theta;
      elapsed = t;
    }
    if (elapsed <= 0.) {return 0.;}
    return sight_.cost(previous-yaw_, elapsed, traj.velocity.x, traj.velocity.theta, rate_);
  }

private:
  std::mutex mutex_;
  rclcpp::Subscription<Observation>::SharedPtr sub_;
  Observation::ConstSharedPtr last_;
  VisualSight sight_{};
  double yaw_{0.}, rate_{0.};
  bool active_{false};
};
}  // namespace rk_cameraman_dwb_critics
PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::VisualTrackingCritic, dwb_core::TrajectoryCritic)
