#include <cmath>
#include <cstdint>
#include <vector>

namespace {

struct Grid {
  const double* data;
  int h;
  int w;
  double resolution;
  double ox;
  double oy;
};

inline int clampi(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

inline double boundary_abs(const Grid& clear, const Grid& inside,
                           double x, double y) {
  const double px = (x - clear.ox) / clear.resolution - 0.5;
  const double py = double(clear.h - 1) - ((y - clear.oy) / clear.resolution - 0.5);
  const int ix = clampi(int(std::nearbyint(px)), 0, clear.w - 1);
  const int iy = clampi(int(std::nearbyint(py)), 0, clear.h - 1);
  const double in_bounds = (px >= 0.0 && px < double(clear.w) &&
                            py >= 0.0 && py < double(clear.h)) ? 1.0 : 0.0;
  const double c = in_bounds * clear.data[size_t(iy) * size_t(clear.w) + size_t(ix)];
  const double d = inside.data[size_t(iy) * size_t(inside.w) + size_t(ix)];
  return std::fabs(c - d);
}

double cost_at(const double* pts, int n, const Grid& clear, const Grid& inside,
               double wall_band, double dx, double dy, double dyaw,
               double cx, double cy) {
  const double c = std::cos(dyaw);
  const double s = std::sin(dyaw);
  double acc = 0.0;
  for (int i = 0; i < n; ++i) {
    const double x = pts[2 * i] - cx;
    const double y = pts[2 * i + 1] - cy;
    const double rx = cx + c * x - s * y + dx;
    const double ry = cy + s * x + c * y + dy;
    double v = boundary_abs(clear, inside, rx, ry);
    if (v > wall_band) v = wall_band;
    acc += v;
  }
  return n > 0 ? acc / double(n) : 0.0;
}

std::vector<double> arange(double start, double stop, double step) {
  std::vector<double> out;
  if (step <= 0.0) return out;
  const long cnt = long(std::ceil((stop - start) / step));
  for (long i = 0; i < cnt; ++i) out.push_back(start + double(i) * step);
  return out;
}

}  // namespace

extern "C" int scan_align_search(const double* pts, int n,
                                 double cx, double cy,
                                 const double* clear_data, const double* inside_data,
                                 int h, int w, double resolution,
                                 double origin_x, double origin_y,
                                 double wall_band,
                                 double trans_range, double rot_range,
                                 double coarse_trans, double coarse_rot,
                                 int fine_steps, double* out) {
  if (!pts || !clear_data || !inside_data || !out || n <= 0 || h <= 0 || w <= 0) return -1;
  const Grid clear{clear_data, h, w, resolution, origin_x, origin_y};
  const Grid inside{inside_data, h, w, resolution, origin_x, origin_y};

  double best_cost = cost_at(pts, n, clear, inside, wall_band, 0.0, 0.0, 0.0, cx, cy);
  double best_dx = 0.0, best_dy = 0.0, best_dr = 0.0;
  const double base = best_cost;

  double tr = trans_range, rr = rot_range;
  double st = coarse_trans, sr = coarse_rot;
  for (int step = 0; step < fine_steps; ++step) {
    const std::vector<double> txs = arange(-tr, tr + 1e-9, st);
    const std::vector<double> tys = txs;
    std::vector<double> trs;
    if (sr > 0.0) trs = arange(-rr, rr + 1e-9, sr);
    else trs.push_back(0.0);
    const double c0dx = best_dx, c0dy = best_dy, c0dr = best_dr;
    for (size_t a = 0; a < trs.size(); ++a) {
      const double ddr = c0dr + trs[a];
      if (std::fabs(ddr) > rot_range) continue;
      for (size_t b = 0; b < txs.size(); ++b) {
        const double ddx = c0dx + txs[b];
        if (std::fabs(ddx) > trans_range) continue;
        for (size_t c = 0; c < tys.size(); ++c) {
          const double ddy = c0dy + tys[c];
          if (std::fabs(ddy) > trans_range) continue;
          const double cst = cost_at(pts, n, clear, inside, wall_band, ddx, ddy, ddr, cx, cy);
          if (cst < best_cost) {
            best_cost = cst;
            best_dx = ddx;
            best_dy = ddy;
            best_dr = ddr;
          }
        }
      }
    }
    tr = st;
    st = st * 0.5;
    rr = sr;
    sr = sr * 0.5;
    if (st < 0.004) break;
  }
  out[0] = best_dx;
  out[1] = best_dy;
  out[2] = best_dr;
  out[3] = best_cost;
  out[4] = base;
  return 0;
}
