#include "dwb_core/dwb_local_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rk_cameraman_dwb_critics
{
// 先由 DWB 自己注册原生插件，再加载继承原生评分器的扩展库。
// 否则 Humble 的 class_loader 可能把原生工厂登记到错误的库。
class LocalPlanner : public dwb_core::DWBLocalPlanner
{
protected:
  void loadCritics() override
  {
    critic_loader_.loadLibraryForClass("dwb_critics::ObstacleFootprintCritic");
    DWBLocalPlanner::loadCritics();
  }
};
}  // namespace rk_cameraman_dwb_critics

PLUGINLIB_EXPORT_CLASS(rk_cameraman_dwb_critics::LocalPlanner, nav2_core::Controller)
