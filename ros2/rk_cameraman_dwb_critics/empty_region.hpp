#pragma once
#include <cmath>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <vector>

// 当前持锁地图的积分表。矩形内没有需要细查的栅格时才能提前返回。
class EmptyRegion {
  std::vector<unsigned> prefix;
  int w = 0, h = 0, r = 0;

 public:
  void build(nav2_costmap_2d::Costmap2D* map, double radius,
             unsigned threshold) {
    w = map->getSizeInCellsX();
    h = map->getSizeInCellsY();
    // 方框外扩一格，覆盖格内偏移、离散线段与坐标舍入。
    r = 1 + int(std::ceil(radius / map->getResolution()));
    prefix.assign((w + 1) * (h + 1), 0);
    const auto* cell = map->getCharMap();
    for (int y = 0; y < h; ++y) {
      unsigned count = 0;
      auto* row = prefix.data() + (w + 1) * (y + 1);
      for (int x = 1; x <= w; ++x) {
        count += (*cell++ >= threshold);
        row[x] = row[x - w - 1] + count;
      }
    }
  }
  bool empty(int x, int y) const {
    if (x < r || y < r || x + r >= w || y + r >= h) return false;
    auto top = prefix.data() + (y - r) * (w + 1);
    auto bot = top + (2 * r + 1) * (w + 1);
    return bot[x + r + 1] - bot[x - r] == top[x + r + 1] - top[x - r];
  }
};
