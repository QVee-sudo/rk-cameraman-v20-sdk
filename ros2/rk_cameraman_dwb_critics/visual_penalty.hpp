#pragma once
#include <algorithm>
#include <cmath>

namespace rk_cameraman_dwb_critics
{
struct VisualSight
{
  double bearing, rate, gimbal, limit, slew, margin;

  bool usable(double age) const
  {
    return age >= 0. && age <= .30 && std::isfinite(bearing) && std::isfinite(rate) &&
           std::isfinite(gimbal) && std::abs(gimbal) <= limit+.16 && limit > 0. && limit < 2.36 &&
           slew > 0. && slew < 10. && margin > 0. && margin < 1.57 && std::abs(rate) <= 2.;
  }

  double cost(double turn, double t, double speed, double yaw_rate, double measured_yaw_rate) const
  {
    // 视线在里程计系中短时匀速外推。只预测转动，不假设已知目标深度或平移视差。
    const double beta = std::remainder(bearing + rate*t - turn, 2.*M_PI);
    const double start = std::clamp(gimbal, -limit, limit);
    const double reachable = std::clamp(beta, std::max(-limit, start-slew*t),
      std::min(limit, start+slew*t));
    const double residual = std::abs(beta-reachable);
    // 画幅边缘前保留 0.17 rad 软余量。优先让云台消化小偏差，临近出画才收速。
    const auto sq = [](double x) {return x*x;};
    const double edge = std::max(0., residual-std::max(0., margin-.17));
    const double reserve = std::max(0., std::abs(beta)-.8*limit);
    // 随外移速度提前协助云台。余量只影响代价，不放开足迹及制动条件。
    // 用预测实际转角估计底盘贡献，避免按瞬间达到候选角速度计算。
    const double outward = std::max(0., (beta >= 0. ? 1. : -1.)*(rate-turn/std::max(.01,t)));
    const double room = std::max(0., limit-std::abs(beta)-.08);
    const double deficit = std::max(0., .55*outward-room);
    return 24.*sq(deficit) + 8.*sq(reserve) + 180.*sq(edge) + 32.*edge*speed +
           .35*sq(yaw_rate-measured_yaw_rate);
  }
};
}  // namespace rk_cameraman_dwb_critics
