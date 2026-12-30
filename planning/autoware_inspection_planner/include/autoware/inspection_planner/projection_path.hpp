// Loose plan (2026-12-30): the path of the robot is the flight of the drone put on the floor and
// moved into the area. One rule only: the robot (a circle of `room` round base_link) stays in
// the area. No cable, no distance to the drone, no turning radius: it never fails while the
// robot stands somewhere in the area at all.
#pragma once
#include "cable_path.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace cable
{
struct ProjectionPath
{
  const Grid2 & f;
  double room;  // [m] base_link to the edge of the area, at least
  mutable int missed = 0, unsnapped = 0;  // samples of the flight left out: no way there / no free place near

  bool free(const int i, const int j) const
  {
    return i >= 0 && j >= 0 && i < f.nx && j < f.ny && f.d[size_t(j) * f.nx + i] >= room;
  }
  int ci(const double x) const { return int(std::floor((x - f.x0) / f.res)); }
  int cj(const double y) const { return int(std::floor((y - f.y0) / f.res)); }
  double cx(const int i) const { return f.x0 + (i + .5) * f.res; }
  double cy(const int j) const { return f.y0 + (j + .5) * f.res; }

  /// The free cell nearest to (x, y) (breadth first, up to `far` metres). False: none.
  bool snap(const double x, const double y, int & oi, int & oj, const double far = 20.) const
  {
    const int i0 = ci(x), j0 = cj(y), R = int(far / f.res);
    if (free(i0, j0)) { oi = i0; oj = j0; return true; }
    double best = 1e18;
    for (int r = 1; r <= R; ++r) {
      for (int di = -r; di <= r; ++di) for (int dj = -r; dj <= r; ++dj) {
        if (std::max(std::abs(di), std::abs(dj)) != r || !free(i0 + di, j0 + dj)) continue;
        const double d = std::hypot(cx(i0 + di) - x, cy(j0 + dj) - y);
        if (d < best) { best = d; oi = i0 + di; oj = j0 + dj; }
      }
      if (best < 1e17 && best < (r - 1) * f.res) return true;  // nothing nearer can come
    }
    return best < 1e17;
  }

  bool line_free(const int ai, const int aj, const int bi, const int bj) const
  {
    const int n = std::max(std::abs(bi - ai), std::abs(bj - aj));
    for (int s = 0; s <= n; ++s) {
      const double t = n ? double(s) / n : 0.;
      if (!free(int(std::lround(ai + t * (bi - ai))), int(std::lround(aj + t * (bj - aj))))) return false;
    }
    return true;
  }

  /// Shortest way over free cells, 8 neighbours, cells from a (not in it) to b. Empty: none.
  std::vector<std::pair<int, int>> way(const int ai, const int aj, const int bi, const int bj) const
  {
    if (line_free(ai, aj, bi, bj)) return {{bi, bj}};
    const size_t N = size_t(f.nx) * f.ny;
    std::vector<float> c(N, 1e30F);
    std::vector<int> from(N, -1);
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    const int a = aj * f.nx + ai, b = bj * f.nx + bi;
    c[a] = 0; q.push({0.F, a});
    while (!q.empty()) {
      const auto [d, k] = q.top(); q.pop();
      if (k == b) break;
      if (d > c[k]) continue;
      const int i = k % f.nx, j = k / f.nx;
      for (int di = -1; di <= 1; ++di) for (int dj = -1; dj <= 1; ++dj) {
        if ((!di && !dj) || !free(i + di, j + dj)) continue;
        const int m = (j + dj) * f.nx + i + di;
        // a little dearer near the edge: it keeps to the middle where it can
        const float e = d + float(std::hypot(di, dj) * f.res * (1. + .5 / std::max(.05F, f.d[m])));
        if (e < c[m]) { c[m] = e; from[m] = k; q.push({e, m}); }
      }
    }
    if (from[b] < 0) return {};
    std::vector<std::pair<int, int>> r;
    for (int k = b; k != a && k >= 0; k = from[k]) r.push_back({k % f.nx, k / f.nx});
    std::reverse(r.begin(), r.end());
    return r;
  }

  /// start: x, y, yaw of the robot. Every step forward; k: the sample of the flight it belongs to.
  std::vector<Step> plan(const std::vector<Drone> & D, const std::vector<double> & start) const
  {
    std::vector<Step> r{{float(start[0]), float(start[1]), float(start[2]), 0, 1}};
    int pi = 0, pj = 0;
    if (!snap(start[0], start[1], pi, pj)) return r;  // no free place at all: it stands
    if (pi != ci(start[0]) || pj != cj(start[1])) r.push_back({float(cx(pi)), float(cy(pj)), 0.F, 0, 1});
    const double gap = .3;  // [m] a new point only this far from the last one
    for (size_t k = 0; k < D.size(); ++k) {
      int ti, tj;
      if (!snap(D[k].x, D[k].y, ti, tj)) { ++unsnapped; continue; }
      if (std::hypot(cx(ti) - r.back().x, cy(tj) - r.back().y) < gap && k + 1 < D.size()) continue;
      const auto w = way(pi, pj, ti, tj);
      if (w.empty()) { ++missed; continue; }  // not reachable from here (another island of the area)
      for (size_t n = 0; n < w.size(); ++n) {
        const bool last = n + 1 == w.size();
        if (!last && std::hypot(cx(w[n].first) - r.back().x, cy(w[n].second) - r.back().y) < gap) continue;
        r.push_back({float(cx(w[n].first)), float(cy(w[n].second)), 0.F, int(k), 1});
      }
      pi = ti; pj = tj;
    }
    // smooth a little (the ends stay), then the heading along the way
    for (int pass = 0; pass < 4; ++pass) {
      auto s = r;
      for (size_t n = 1; n + 1 < r.size(); ++n) {
        const float x = (r[n - 1].x + 2 * r[n].x + r[n + 1].x) / 4, y = (r[n - 1].y + 2 * r[n].y + r[n + 1].y) / 4;
        if (f.at(x, y) >= room) { s[n].x = x; s[n].y = y; }
      }
      r = s;
    }
    // 2026-12-30: where the way turns back (> 100 deg: the drone goes back along the wall) the robot
    // changes gear instead of turning on the spot (the first try cut those parts away: 8.5 m of
    // path for 101 m of flight, then the robot ran off to the next part). Yaw = the body.
    if (r.size() < 2) return r;
    std::vector<double> dir(r.size(), 0.0);  // of the piece that ends at n
    for (size_t n = 1; n < r.size(); ++n) dir[n] = std::atan2(r[n].y - r[n - 1].y, r[n].x - r[n - 1].x);
    int8_t gear = std::cos(dir[1] - start[2]) >= 0.0 ? 1 : -1;
    r[0].gear = gear;
    r[1].gear = gear;
    for (size_t n = 2; n < r.size(); ++n) {
      if (std::abs(std::remainder(dir[n] - dir[n - 1], 2.0 * M_PI)) > 100.0 * M_PI / 180.0) gear = int8_t(-gear);
      r[n].gear = gear;
    }
    for (size_t n = 1; n < r.size(); ++n) {
      double d = dir[n];
      if (n + 1 < r.size() && r[n + 1].gear == r[n].gear) {  // along both pieces of the same gear
        d = std::atan2(std::sin(dir[n]) + std::sin(dir[n + 1]), std::cos(dir[n]) + std::cos(dir[n + 1]));
      }
      r[n].yaw = float(r[n].gear > 0 ? d : d + M_PI);
    }
    return r;
  }
};
}  // namespace cable
