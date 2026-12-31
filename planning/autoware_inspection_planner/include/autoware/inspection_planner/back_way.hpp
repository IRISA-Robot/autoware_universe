// The robot follows a known way of the drone to or from an interruption: mostly backwards (roller to the drone), on the side of the
// pillars on which the cable stays free. Same search as in the offline calculation of 2026-12-31 (inspeksi/pindah/semua_target_v4).
#pragma once
#include "side_route.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <queue>
#include <utility>
#include <vector>

namespace cable
{
/// Which sample of the drone's way belongs to every pose: about 2.7 m away and the drone behind it; flight[begin]: it is there.
inline void back_times(std::vector<Step> & way, const std::vector<Drone> & flight, const size_t begin)
{
  constexpr double DT = .5, DS = .125, V = 1.0, LIKE = 2.7;
  const size_t n = way.size();
  if (n < 2) return;
  std::vector<double> s(n, 0.), t(begin + 1, 0.);
  for (size_t i = 1; i < n; ++i) s[i] = s[i - 1] + std::hypot(way[i].x - way[i - 1].x, way[i].y - way[i - 1].y);
  for (size_t k = 1; k <= begin; ++k) {
    const auto & a = flight[k - 1], & b = flight[k];
    t[k] = t[k - 1] + std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z)) / std::max(.05, b.v);
  }
  const int S = static_cast<int>(s.back() / DS) + 1, T = static_cast<int>(t.back() / DT) + 1, M = static_cast<int>(V * DT / DS);
  std::vector<size_t> at(S);
  for (int i = 0; i < S; ++i) at[i] = std::min<size_t>(std::lower_bound(s.begin(), s.end(), i * DS) - s.begin(), n - 1);
  std::vector<float> c(S, 1e9F), next(S);
  std::vector<std::vector<int8_t>> from(T, std::vector<int8_t>(S, 0));
  c[0] = 0.F;
  std::vector<size_t> of(T);
  for (int j = 0; j < T; ++j) {
    const size_t k = std::min<size_t>(std::lower_bound(t.begin(), t.end(), j * DT) - t.begin(), begin);
    of[j] = k;
    for (int i = 0; i < S; ++i) {
      float best = 1e9F;
      for (int m = 0; m <= std::min(M, i); ++m) if (const float e = c[i - m] + .004F * m; e < best) best = e, from[j][i] = static_cast<int8_t>(m);
      const auto & p = way[at[i]];
      const double dx = flight[k].x - (p.x - .3 * std::cos(p.yaw)), dy = flight[k].y - (p.y - .3 * std::sin(p.yaw));
      const double away = std::hypot(flight[k].x - p.x, flight[k].y - p.y), side = std::abs(std::remainder(std::atan2(dy, dx) - p.yaw - M_PI, 2 * M_PI)) * 180 / M_PI;
      next[i] = best + static_cast<float>(std::pow(std::max(0., std::abs(away - LIKE) - .5), 2) + (side > 90 && away > .7 ? 3. : 0.) + std::max(0., side - 60) / 60);
    }
    // near the end of the drone's way it should not be far behind
    if (j == T - 1) for (int i = 0; i < S; ++i) next[i] += .02F * (S - 1 - i);
    c.swap(next);
  }
  int i = static_cast<int>(std::min_element(c.begin(), c.end()) - c.begin());
  std::vector<int> k(S, static_cast<int>(begin));
  for (int j = T - 1; j >= 0; --j) {
    for (int m = 0; m <= from[j][i]; ++m) k[i - m] = static_cast<int>(of[j]);
    i -= from[j][i];
  }
  for (size_t p = 0, q = 0; p < n; ++p) {
    while (q + 1 < static_cast<size_t>(S) && at[q] < p) ++q;
    way[p].k = p + 1 == n ? k[S - 1] : k[q];
  }
}

/// start, goal: x y yaw. pillars: how the cable is wound now. begin: sample of the flight at which the inspection begins. Empty: none.
inline std::vector<Step> back_way(
  const Grid2 & floor, const Grid3 & space, const std::array<double, 3> & start, const std::array<double, 3> & goal, const std::vector<Round> & pillars,
  const std::vector<Drone> & flight, const size_t begin, const double limit, double * winds = nullptr)
{
  const auto side = side_route(floor, .45, {start[0], start[1]}, {goal[0], goal[1]}, pillars, flight, begin, 2.6, 40.);
  if (side.way.empty()) return {};
  if (winds) *winds = side.winds;
  struct N { float x, y, a, g; int back; int8_t gear, k; };
  const double t_end = Planner::steady_now() + limit;
  // [m] of every cell to that way, once: not for every pose again
  Grid2 off = floor;
  for (int j = 0; j < off.ny; ++j) for (int i = 0; i < off.nx; ++i) {
    auto & o = off.d[size_t(j) * off.nx + i];
    if (o <= 0) { o = 9.F; continue; }
    const double x = off.x0 + (i + .5) * off.res, y = off.y0 + (j + .5) * off.res;
    double d = 1e9;
    for (const auto & c : side.way) d = std::min(d, (c[0] - x) * (c[0] - x) + (c[1] - y) * (c[1] - y));
    o = static_cast<float>(std::sqrt(d));
  }
  const auto beside = [&](const double x, const double y) {
    const int i = static_cast<int>((x - off.x0) / off.res), j = static_cast<int>((y - off.y0) / off.res);
    return i < 0 || j < 0 || i >= off.nx || j >= off.ny ? 9. : double(off.d[size_t(j) * off.nx + i]);
  };
  for (const auto & [wide, radius] : {std::pair{3.2, 1.5}, {3.2, 1.3}, {6., 1.3}}) {
    auto field = floor;
    for (size_t i = 0; i < field.d.size(); ++i) if (field.d[i] > 0) field.d[i] = std::min(field.d[i], float(wide - off.d[i]));
    Param p;
    p.body_min = 0;
    const Planner q(field, space, p);
    constexpr int H = 48;
    constexpr double cell = .15, step = .25;
    std::vector<N> pool{{float(start[0]), float(start[1]), float(start[2]), 0, -1, 0, 0}};
    std::map<std::array<int, 4>, float> seen;
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> open;
    open.push({0, 0});
    const auto key = [&](const N & e) {
      return std::array<int, 4>{int(std::floor(e.x / cell)), int(std::floor(e.y / cell)), int(std::floor(std::remainder(e.a, 2 * M_PI) / (2 * M_PI / H) + H)) % H, e.gear};
    };
    int best = -1;
    while (!open.empty() && best < 0) {
      if (Planner::steady_now() > t_end) return {};
      const int id = open.top().second;
      open.pop();
      const N e = pool[id];
      if (const auto it = seen.find(key(e)); it != seen.end() && it->second < e.g - 1e-4) continue;
      if (std::hypot(e.x - goal[0], e.y - goal[1]) < .2 && std::abs(std::remainder(e.a - goal[2], 2 * M_PI)) < .13) {
        best = id;
        break;
      }
      for (const int g : {-1, 1}) for (int u = -2; u <= 2; ++u) {
        N m = e;
        const double w = g * step * u * .5 / radius, mid = e.a + w / 2;
        m.x += g * step * std::cos(mid);
        m.y += g * step * std::sin(mid);
        m.a += w;
        m.gear = g;
        m.k = u;
        m.back = id;
        const double body = q.body(m.x, m.y, m.a);
        if (body < .03 && body <= q.body(e.x, e.y, e.a)) continue;  // it may already stand nearer than that: then only away
        const double dl = beside(m.x, m.y);
        m.g += step * (g < 0 ? 1 : 3) + .06 * u * u * .25 + .05 * std::abs(u - e.k) + (e.gear && g != e.gear ? 6 : 0) + .15 * step * std::max(0., dl - .6) + step * .6 * std::max(0., .4 - body);
        auto & o = seen[key(m)];
        if (o > 0 && o <= m.g) continue;
        o = m.g;
        pool.push_back(m);
        open.push({m.g + .9F * float(std::hypot(m.x - goal[0], m.y - goal[1])), int(pool.size()) - 1});
      }
    }
    if (best < 0) continue;
    std::vector<Step> way;
    for (int i = best; i >= 0; i = pool[i].back) way.push_back({pool[i].x, pool[i].y, pool[i].a, 0, pool[i].gear});
    std::reverse(way.begin(), way.end());
    if (way.size() > 1) way[0].gear = way[1].gear;
    back_times(way, flight, begin);
    return way;
  }
  return {};
}
}  // namespace cable
