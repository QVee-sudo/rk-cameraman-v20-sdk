#include <math.h>
#include <stdint.h>

// 相机坐标转到调平坐标，保留两次旋转的运算顺序。
static inline double dot(const double* r, const double* v) {
  return r[0] * v[0] + r[1] * v[1] + r[2] * v[2];
}

// 遍历一次，同时写出有效射线、清空点、调平坐标，保持原像素顺序。
void project(int h, int w, int dy, int dx, float limit, const float* z,
             const double* rays, const double* a, const double* b,
             const double* offset, double height, double* xyz, double* level,
             float* clear, int* counts) {
  int n = 0, c = 0;
  for (int y = 0; y < h; ++y) {
    const int row = y % dy == 0;
    for (int x = 0; x < w; ++x) {
      int i = y * w + x;
      if (!(z[i] >= .06f && z[i] <= limit)) continue;
      double* p = xyz + 3 * n;
      p[0] = rays[3 * i] * z[i];
      p[1] = rays[3 * i + 1] * z[i];
      p[2] = z[i];
      if (row && x % dx == 0) {
        for (int k = 0; k < 3; ++k) clear[3 * c + k] = p[k];
        ++c;
      }
      double t[3];
      for (int k = 0; k < 3; ++k) t[k] = dot(a + 3 * k, p) + offset[k];
      for (int k = 0; k < 3; ++k) level[3 * n + k] = dot(b + 3 * k, t);
      level[3 * n + 2] += height;
      ++n;
    }
  }
  counts[0] = n;
  counts[1] = (20 * n < h * w) ? 0 : c;
}

// 保留原近地点顺序和每三个有效点取首个的采样相位。
int near_points(int n, const double* level, double* fit) {
  int m = 0;
  for (int i = 0; i < n; i++) {
    const double* p = level + 3 * i;
    if (p[0] >= .25 && p[0] <= 2.7 && fabs(p[2]) < .115) {
      if (m % 3 == 0)
        for (int k = 0; k < 3; ++k) fit[m + k] = p[k];
      ++m;
    }
  }
  return m < 35 ? 0 : (m + 2) / 3;
}

// 仅一次扫描完成地面修正和障碍点筛选，直接输出 PointCloud2 的 float32。
int obstacles(int n, const double* level, const double* xyz,
              const double* plane, float* out) {
  int m = 0;
  for (int i = 0; i < n; i++) {
    const double* p = level + 3 * i;
    double h = p[2] - (plane[0] * p[0] + plane[1] * p[1] + plane[2]);
    if (h > .025 && h < .65) {
      for (int k = 0; k < 3; k++) out[3 * m + k] = xyz[3 * i + k];
      ++m;
    }
  }
  return m;
}

// 先求每行最近占用点的横向距离平方，再逐列计算抛物线下包络。
// 输入 0 为障碍。无障碍、过大地图和内存不足均回退到 SciPy。
#include <stdlib.h>
int edt(int h, int w, const uint8_t* free_cell, double* out) {
  if (h < 1 || w < 1 || h > 8192 || w > 8192) return 0;
  int* v = malloc(h * sizeof(int));
  double *cut = malloc(h * sizeof(double)), *cost = malloc(h * sizeof(double));
  if (!v || !cut || !cost) {
    free(v);
    free(cut);
    free(cost);
    return 0;
  }
  int seen = 0;
  for (int y = 0; y < h; y++) {
    int last = -20000;
    double* row = out + y * w;
    for (int x = 0; x < w; x++) {
      if (!free_cell[y * w + x]) {
        last = x;
        seen = 1;
      }
      row[x] = (x - last) * (x - last);
    }
    last = w + 20000;
    for (int x = w - 1; x >= 0; x--) {
      if (!free_cell[y * w + x]) last = x;
      int sq = (last - x) * (last - x);
      if (sq < row[x]) row[x] = sq;
    }
  }
  for (int x = 0; x < w; x++) {
    int k = -1;
    for (int y = 0; y < h; y++) {
      cost[y] = out[y * w + x];
      if (cost[y] >= 400000000) continue;
      double t = -INFINITY;
      while (k >= 0) {
        int a = v[k];
        t = (cost[y] - cost[a] + y * y - a * a) / (2. * (y - a));
        if (t > cut[k]) break;
        --k;
      }
      v[++k] = y;
      cut[k] = k ? t : -INFINITY;
    }
    if (k < 0) continue;
    int j = 0;
    for (int y = 0; y < h; y++) {
      while (j < k && cut[j + 1] < y) ++j;
      int d = y - v[j];
      out[y * w + x] = sqrt(cost[v[j]] + d * d);
    }
  }
  free(v);
  free(cut);
  free(cost);
  return seen;
}
