// 与原地面拟合一样，先拟合全部近地点，再用残差中位数和 MAD 剔除两轮离群点。
// 仅对几何条件良好的点集走快速路径，接近退化或分界时由 Python 的 SVD 复核。
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace {
double median(double* a, int n) {
  auto mid = a + n / 2;
  std::nth_element(a, mid, a + n);
  return n % 2 ? *mid : 0.5 * (*mid + *std::max_element(a, mid));
}

// 平移到质心，解两个斜率。截距从均值恢复。
bool fit(const double* xyz, int n, const double* residual, double center,
         double limit, double* plane) {
  double x = 0, y = 0, z = 0;
  double xx = 0, xy = 0, yy = 0, xz = 0, yz = 0;
  int count = 0;
  for (int i = 0; i < n; ++i) {
    if (residual) {
      const double gap = std::abs(residual[i] - center) - limit;
      if (std::abs(gap) < 1e-10) return false;
      if (gap > 0) continue;
    }
    const double* p = xyz + 3*i;
    x += p[0]; y += p[1]; z += p[2];
    xx += p[0]*p[0]; xy += p[0]*p[1]; yy += p[1]*p[1];
    xz += p[0]*p[2]; yz += p[1]*p[2];
    ++count;
  }
  if (count < 3 || count < 0.60 * n) return false;
  x /= count; y /= count; z /= count;
  xx -= count*x*x; xy -= count*x*y; yy -= count*y*y;
  xz -= count*x*z; yz -= count*y*z;
  const double det = xx*yy - xy*xy;
  if (!(det > 1e-4 * (xx + yy) * (xx + yy))) return false;
  plane[0] = (xz*yy - yz*xy) / det;
  plane[1] = (yz*xx - xz*xy) / det;
  plane[2] = z - plane[0]*x - plane[1]*y;
  return true;
}
}  // namespace

extern "C" int fit_floor(const double* xyz, int n, double* residual,
                         double* scratch, double* plane) {
  if (!fit(xyz,n,nullptr,0,0,plane)) return 0;
  for (int pass = 0; pass < 2; ++pass) {
    for (int i = 0; i < n; ++i) {
      const double* p = xyz + 3*i;
      scratch[i] = residual[i] = p[2] - (p[0]*plane[0] + p[1]*plane[1] + plane[2]);
    }
    const double center = median(scratch,n);
    for (int i = 0; i < n; ++i) scratch[i] = std::abs(residual[i]-center);
    const double limit = std::max(0.006, 3.0*median(scratch,n));
    if (!fit(xyz,n,residual,center,limit,plane)) return 0;
  }
  return std::hypot(plane[0],plane[1]) < .12-1e-10 && std::abs(plane[2]) < .12-1e-10;
}
