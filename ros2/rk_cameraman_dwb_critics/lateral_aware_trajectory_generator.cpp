#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "dwb_plugins/standard_traj_generator.hpp"
#include "dwb_plugins/xy_theta_iterator.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rk_cameraman_dwb_critics
{

class LateralAwareIterator : public dwb_plugins::XYThetaIterator
{
public:
  LateralAwareIterator(double lateral_limit, double spin_transition_yaw_rate)
  : lateral_limit_(lateral_limit), spin_transition_yaw_rate_(spin_transition_yaw_rate) {}

  void setLinearSpeedLimit(double value, bool percentage)
  {
    if (std::isfinite(value) && value >= 0.0) {
      const std::lock_guard<std::mutex> lock(limit_mutex_);
      linear_limit_ = value;
      percentage_ = percentage;
    }
  }

  void startNewIteration(
    const nav_2d_msgs::msg::Twist2D & current, double dt) override
  {
    using dwb_plugins::OneDVelocityIterator;
    samples_.clear();
    next_ = 0;
    auto kinematics = kinematics_handler_->getKinematics();
    const auto scale = linearScale(kinematics.getMaxSpeedXY());
    const auto max_x = kinematics.getMaxX() * scale;
    const auto max_y = kinematics.getMaxY() * scale;
    const auto max_xy = kinematics.getMaxSpeedXY() * scale;
    const auto min_speed_xy = kinematics.getMinSpeedXY();
    const auto min_speed_theta = kinematics.getMinSpeedTheta();
    if (kinematics.getMinX() > max_x || kinematics.getMinY() > max_y) {
      return;
    }

    OneDVelocityIterator x(
      current.x, kinematics.getMinX(), max_x, kinematics.getAccX(), kinematics.getDecelX(),
      dt, vx_samples_);
    OneDVelocityIterator y(
      current.y, kinematics.getMinY(), max_y, kinematics.getAccY(), kinematics.getDecelY(),
      dt, vy_samples_);
    const auto measured_speed = std::hypot(current.x, current.y);
    for (; !x.isFinished(); ++x) {
      for (y.reset(); !y.isFinished(); ++y) {
        const auto vx = x.getVelocity();
        const auto vy = y.getVelocity();
        const auto speed = std::hypot(vx, vy);
        if (max_xy >= 0.0 && speed > max_xy + 1e-9) {
          continue;
        }

        // 原地能充分转向。仍有前进余速时按当前与候选速度中较大者约束侧向加速度。
        auto yaw_cap = kinematics.getMaxTheta();
        if (speed <= 1e-6 && measured_speed > 0.05) {
          // 边减速边切原地转时，随余速消退逐步放开原地偏航上限。
          const auto moving_fraction = std::min(1.0, (measured_speed - 0.05) / (0.60 - 0.05));
          yaw_cap -= moving_fraction * (yaw_cap - std::min(yaw_cap, spin_transition_yaw_rate_));
        }
        const auto envelope_speed = std::max(speed, measured_speed);
        if (envelope_speed * yaw_cap > lateral_limit_) {
          yaw_cap = lateral_limit_ / envelope_speed;
        }
        OneDVelocityIterator theta(
          current.theta, -yaw_cap, yaw_cap, kinematics.getAccTheta(),
          kinematics.getDecelTheta(), dt, vtheta_samples_);
        for (; !theta.isFinished(); ++theta) {
          const auto yaw = theta.getVelocity();
          // 与速度接收端使用同一零值容差，防止奇数档采样留下浮点残差。
          if (speed < 1.e-8 && std::abs(yaw) < 1.e-8) {
            continue;
          }
          if (min_speed_xy >= 0.0 && min_speed_theta >= 0.0 &&
            speed * speed + dwb_plugins::EPSILON < min_speed_xy * min_speed_xy &&
            std::abs(yaw) + dwb_plugins::EPSILON < min_speed_theta)
          {
            continue;
          }
          nav_2d_msgs::msg::Twist2D sample;
          sample.x = vx;
          sample.y = vy;
          sample.theta = yaw;
          samples_.push_back(sample);
        }
      }
    }
  }

  bool hasMoreTwists() override {return next_ < samples_.size();}
  nav_2d_msgs::msg::Twist2D nextTwist() override {return samples_.at(next_++);}

private:
  double linearScale(double max_speed_xy)
  {
    const std::lock_guard<std::mutex> lock(limit_mutex_);
    if (linear_limit_ == nav2_costmap_2d::NO_SPEED_LIMIT || max_speed_xy <= 0.0) {
      return 1.0;
    }
    return std::min(1.0, linear_limit_ / (percentage_ ? 100.0 : max_speed_xy));
  }

  const double lateral_limit_;
  const double spin_transition_yaw_rate_;
  std::mutex limit_mutex_;
  double linear_limit_{nav2_costmap_2d::NO_SPEED_LIMIT};
  bool percentage_{false};
  std::vector<nav_2d_msgs::msg::Twist2D> samples_;
  std::size_t next_{0};
};

class LateralAwareTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator
{
public:
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    if (velocity_iterator_) {
      // Nav2 的线速限制对原生采样器会一起缩放角速度，V20 在采样时独立约束两者。
      std::static_pointer_cast<LateralAwareIterator>(velocity_iterator_)->setLinearSpeedLimit(
        speed_limit, percentage);
    }
  }

protected:
  void initializeIterator(const nav2_util::LifecycleNode::SharedPtr & node) override
  {
    const auto parameter = plugin_name_ + ".lateral_acceleration_limit";
    nav2_util::declare_parameter_if_not_declared(node, parameter, rclcpp::ParameterValue(1.6));
    const double lateral_limit = node->get_parameter(parameter).as_double();
    if (!std::isfinite(lateral_limit) || lateral_limit <= 0.0) {
      throw std::invalid_argument(parameter + " must be positive and finite");
    }
    const auto spin_parameter = plugin_name_ + ".spin_transition_yaw_rate";
    nav2_util::declare_parameter_if_not_declared(
      node, spin_parameter, rclcpp::ParameterValue(lateral_limit / 3.0));
    const double spin_yaw_rate = node->get_parameter(spin_parameter).as_double();
    if (!std::isfinite(spin_yaw_rate) || spin_yaw_rate <= 0.0) {
      throw std::invalid_argument(spin_parameter + " must be positive and finite");
    }
    auto iterator = std::make_shared<LateralAwareIterator>(lateral_limit, spin_yaw_rate);
    iterator->initialize(node, kinematics_handler_, plugin_name_);
    velocity_iterator_ = std::move(iterator);
  }
};

}  // namespace rk_cameraman_dwb_critics

PLUGINLIB_EXPORT_CLASS(
  rk_cameraman_dwb_critics::LateralAwareTrajectoryGenerator, dwb_core::TrajectoryGenerator)
