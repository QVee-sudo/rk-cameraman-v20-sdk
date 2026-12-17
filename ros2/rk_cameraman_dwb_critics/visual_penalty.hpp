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
    // 云台可转至侧后方，但车头协助仍从 60° 开始。更小行程的设备保留原 80% 阈值。
    constexpr double deg = M_PI / 180.;
    const double assist = std::min(60.*deg, .8*limit);
    const double reserve = std::max(0., std::abs(beta)-assist);
    // 用候选实际预测转角扣除底盘贡献。画面外移越快，越需要给下一帧留出时间。
    const double outward = std::max(0., (beta >= 0. ? 1. : -1.)*(rate-turn/std::max(.01,t)));
    const double padding = std::min(15.*deg, 5.*deg + .10*outward);
    const double edge = std::max(0., residual - std::max(0., margin-padding));
    // 预估快速外移时还剩多少角度可供追踪，按实际可用行程计算。
    const double room = std::max(0., limit-std::abs(beta)-.08);
    const double deficit = std::max(0., .55*outward-room);
    const auto sq = [](double x) {return x*x;};
    return 24.*sq(deficit) + 8.*sq(reserve) + 180.*sq(edge) + 32.*edge*speed +
           .35*sq(yaw_rate-measured_yaw_rate);
  }
};
}  // namespace rk_cameraman_dwb_critics
