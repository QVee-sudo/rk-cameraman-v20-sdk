#include <algorithm>
#include <dwb_critics/goal_align.hpp>
#include <dwb_critics/path_align.hpp>
#include <nav_2d_utils/path_ops.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <type_traits>

// 仅适用 Humble 1.1.20 的四邻域、单位代价、无阻断传播。障碍检查仍由原插件执行。
namespace rk_cameraman_dwb_critics {
template <class Base>
class Fast : public Base {
  using Base::cell_values_;
  using Base::costmap_;
  static constexpr bool path =
      std::is_base_of_v<dwb_critics::PathDistCritic, Base>;
  static constexpr bool pa = std::is_same_v<Base, dwb_critics::PathAlignCritic>;
  static constexpr bool ga = std::is_same_v<Base, dwb_critics::GoalAlignCritic>;
  using Pose = geometry_msgs::msg::Pose2D;
  using Plan = nav_2d_msgs::msg::Path2D;
  using Vel = nav_2d_msgs::msg::Twist2D;

  bool fill(const Pose& p, const Pose& g, const Plan& plan) {
    const int w = costmap_->getSizeInCellsX(), h = costmap_->getSizeInCellsY();
    const size_t n = size_t(w) * h;
    this->obstacle_score_ = n;
    this->unreachable_score_ = n + 1;
    cell_values_.resize(n);
    auto* a = cell_values_.data();
    if constexpr (path) {
      std::fill_n(a, n, this->unreachable_score_);
      bool found = false;
      // 未命中的整行初值相同，水平传播不改变任何单元。
      std::vector<bool> seeded(h, false);
      int top = h, bottom = -1;
      auto adjusted =
          nav_2d_utils::adjustPlanResolution(plan, costmap_->getResolution());
      for (const auto& pt : adjusted.poses) {
        unsigned x, y;
        if (costmap_->worldToMap(pt.x, pt.y, x, y) &&
            costmap_->getCost(x, y) != nav2_costmap_2d::NO_INFORMATION) {
          a[costmap_->getIndex(x, y)] = 0;
          found = true;
          seeded[y] = true;
          top = std::min(top, int(y));
          bottom = std::max(bottom, int(y));
        } else if (found)
          break;
      }
      if (!found) return false;
      // 先求同行最近种子的水平距离，再沿列求最小值，保留完整地图。
      for (int y = top; y <= bottom; ++y) {
        if (!seeded[y]) continue;
        double* r = a + y * w;
        for (int x = 1; x < w; ++x) r[x] = std::min(r[x], r[x - 1] + 1);
        for (int x = w - 2; x >= 0; --x) r[x] = std::min(r[x], r[x + 1] + 1);
      }
      for (int y = top + 1; y < h; ++y)
        for (int x = 0; x < w; ++x) {
          int i = y * w + x;
          a[i] = std::min(a[i], a[i - w] + 1);
        }
      for (int y = bottom - 1; y >= 0; --y)
        for (int x = 0; x < w; ++x) {
          int i = y * w + x;
          a[i] = std::min(a[i], a[i + w] + 1);
        }
    } else {
      unsigned u, v;
      Plan shifted;
      const Plan* q = &plan;
      if constexpr (ga) {
        shifted = plan;
        double angle = std::atan2(g.y - p.y, g.x - p.x);
        shifted.poses.back().x +=
            this->forward_point_distance_ * std::cos(angle);
        shifted.poses.back().y +=
            this->forward_point_distance_ * std::sin(angle);
        q = &shifted;
      }
      if (!this->getLastPoseOnCostmap(*q, u, v)) {
        std::fill_n(a, n, this->unreachable_score_);
        return false;
      }
      for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
          a[y * w + x] = std::abs(x - int(u)) + std::abs(y - int(v));
    }
    return true;
  }

 public:
  bool prepare(const Pose& p, const Vel& v, const Pose& g,
               const Plan& plan) override {
    if constexpr (pa) {
      double x = p.x - g.x, y = p.y - g.y, d = this->forward_point_distance_;
      this->zero_scale_ = !(x * x + y * y > d * d);
      if (this->zero_scale_) return Base::prepare(p, v, g, plan);
    }
    if (plan.poses.empty()) return false;
    return fill(p, g, plan);
  }
};
using PathDist = Fast<dwb_critics::PathDistCritic>;
using PathAlign = Fast<dwb_critics::PathAlignCritic>;
using GoalDist = Fast<dwb_critics::GoalDistCritic>;
using GoalAlign = Fast<dwb_critics::GoalAlignCritic>;
}  // namespace rk_cameraman_dwb_critics
PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::PathDist,
                       dwb_core::TrajectoryCritic)
PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::PathAlign,
                       dwb_core::TrajectoryCritic)
PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::GoalDist,
                       dwb_core::TrajectoryCritic)
PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::GoalAlign,
                       dwb_core::TrajectoryCritic)

#include <dwb_core/exceptions.hpp>
#include <dwb_critics/obstacle_footprint.hpp>

#include "empty_region.hpp"
namespace rk_cameraman_dwb_critics {
class FootprintCritic : public dwb_critics::ObstacleFootprintCritic {
  using Parent = dwb_critics::ObstacleFootprintCritic;
  EmptyRegion region;
  bool fast = false;

 public:
  bool prepare(const geometry_msgs::msg::Pose2D& p,
               const nav_2d_msgs::msg::Twist2D& v,
               const geometry_msgs::msg::Pose2D& g,
               const nav_2d_msgs::msg::Path2D& path) override {
    if (!Parent::prepare(p, v, g, path)) {
      fast = false;
      return false;
    }
    double radius = 0;
    for (const auto& pt : footprint_spec_)
      radius = std::max(radius, std::hypot(pt.x, pt.y));
    region.build(costmap_, radius, 1);
    fast = true;
    return true;
  }
  double scorePose(const geometry_msgs::msg::Pose2D& p) override {
    unsigned x, y;
    if (fast && costmap_->worldToMap(p.x, p.y, x, y) && region.empty(x, y))
      return 0.;
    return Parent::scorePose(p);
  }
};
}  // namespace rk_cameraman_dwb_critics
PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::FootprintCritic,
                       dwb_core::TrajectoryCritic)
