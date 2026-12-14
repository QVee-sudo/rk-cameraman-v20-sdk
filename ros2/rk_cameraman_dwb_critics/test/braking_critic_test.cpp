#include "gtest/gtest.h"
#include "../braking_critic.cpp"

namespace rk_cameraman_dwb_critics
{
// 直接用 DWB 的代价地图、候选轨迹和异常类型。测试输入按启动文件的单位构造。
class BrakingCriticTest : public testing::Test
{
protected:
  nav2_costmap_2d::Costmap2D grid{800, 400, 0.025, -2., -5., 0};
  BrakingCritic critic;

  void SetUp() override
  {
    critic.costmap_ = &grid;
    critic.half_width_ = 0.23;
    critic.speeds_ = {0., 1., 1.30, 1.45, 2., 2.50, 2.80, 3., 3.15, 3.30};
    critic.distances_ = {.57, 1.60, 2.10, 2.40, 4.10, 5.20, 5.60, 5.90, 6.45, 8.00};
    critic.preview_s_ = .15;
    critic.prepared_ = true;
  }

  void mark(double x, double y, unsigned char cost = nav2_costmap_2d::LETHAL_OBSTACLE)
  {
    unsigned int mx, my;
    ASSERT_TRUE(grid.worldToMap(x, y, mx, my));
    grid.setCost(mx, my, cost);
  }

  double score(double vx, double yaw_rate, double measured = 0., double measured_yaw = 0.)
  {
    nav_2d_msgs::msg::Twist2D odom;
    odom.x = critic.measured_speed_ = measured;
    odom.theta = measured_yaw;
    critic.residual_motion_blocked_ = critic.hitsObstacleWhileBraking(odom);
    dwb_msgs::msg::Trajectory2D t;
    t.velocity.x = vx;
    t.velocity.theta = yaw_rate;
    for (int i = 1; i <= 85; ++i) {
      geometry_msgs::msg::Pose2D p;
      const double dt = i * .02;
      p.theta = yaw_rate * dt;
      p.x = yaw_rate == 0. ? vx * dt : vx * std::sin(p.theta) / yaw_rate;
      p.y = yaw_rate == 0. ? 0. : vx * (1. - std::cos(p.theta)) / yaw_rate;
      t.poses.push_back(p);
    }
    return critic.scoreTrajectory(t);
  }
};

TEST_F(BrakingCriticTest, UnknownPastTrajectoryEndRestrictsSpeed)
{
  mark(1.30, 0., nav2_costmap_2d::NO_INFORMATION);
  EXPECT_DOUBLE_EQ(score(.3, 0., .3), 0.);
  EXPECT_THROW(score(.8, 0., .3), dwb_core::IllegalTrajectoryException);
}

TEST_F(BrakingCriticTest, MeasuredOverspeedExtendsBrakingPastPrediction)
{
  // 三米每秒候选前视 5.90 + 0.45 米，实速 3.15 时需要 6.45 米。
  mark(6.40, 0., nav2_costmap_2d::NO_INFORMATION);
  EXPECT_DOUBLE_EQ(score(3., 0., 3.), 0.);
  EXPECT_THROW(score(3., 0., 3.15), dwb_core::IllegalTrajectoryException);
}

TEST_F(BrakingCriticTest, TurnDoesNotDiscardStraightResidual)
{
  mark(3.1774, -.06236);
  EXPECT_THROW(score(3., .35, 3.0006, .35004), dwb_core::IllegalTrajectoryException);
  EXPECT_DOUBLE_EQ(score(0., 0., 3.0006, .35004), 0.);
}

TEST_F(BrakingCriticTest, OccupiedCrossSectionRejectsStraightButAllowsClearArc)
{
  mark(1.25, -.18);
  EXPECT_THROW(score(.74, 0.), dwb_core::IllegalTrajectoryException);
  EXPECT_DOUBLE_EQ(score(.74, .35), 0.);
}

TEST_F(BrakingCriticTest, LethalAndInflatedCellsAreDistinct)
{
  mark(.41, .20, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_DOUBLE_EQ(score(1., .14), 0.);
  mark(.41, .20);
  EXPECT_THROW(score(1., .14), dwb_core::IllegalTrajectoryException);
}
}  // namespace rk_cameraman_dwb_critics
