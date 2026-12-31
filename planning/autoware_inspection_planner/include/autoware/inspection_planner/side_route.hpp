// Which side of the pillars the robot has to pass while the drone flies to its next target: the cable between them must not
// be wound round one at the end. The shortest way over the floor on those sides, as cells; the plan is then searched near it.
#pragma once
#include "cable_path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <queue>
#include <unordered_map>
#include <vector>

namespace cable
{
/// The pillar, and how far round it the drone is ahead of the robot at the beginning.
struct Round
{
  double x, y;
  double turn;  // [rad]
};

struct SideRoute
{
  std::vector<std::array<double, 2>> way;  // empty: none
  double winds = 0;                        // [rad] at most, from when the robot is there and the inspection begins
};

/// most: [rad] free; more than that is worth a way `worth` metres longer per rad: near the drone is as good as a free cable.
inline SideRoute side_route(
  const Grid2 & floor, const double room, const std::array<double, 2> & start, const std::array<double, 2> & goal, const std::vector<Round> & pillars,
  const std::vector<Drone> & flight, const size_t begin, const double most = 4.2, const double worth = 8.)
{
  constexpr double cell = .2, TURN = 2 * M_PI;
  constexpr size_t MAX = 1500000;
  const size_t N = std::min<size_t>(pillars.size(), 10);
  const int nx = floor.nx * floor.res / cell, ny = floor.ny * floor.res / cell;
  const auto cx = [&](const int i) { return floor.x0 + (i + .5) * cell; };
  const auto cy = [&](const int j) { return floor.y0 + (j + .5) * cell; };
  const auto snap = [&](const std::array<double, 2> & p) {  // the nearest cell with room
    int best = -1;
    double d = 3.;
    for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
      const double e = std::hypot(cx(i) - p[0], cy(j) - p[1]);
      if (e < d && floor.at(cx(i), cy(j)) >= room) {
        d = e;
        best = j * nx + i;
      }
    }
    return best;
  };
  const int from = snap(start), to = snap(goal);
  if (from < 0 || to < 0 || flight.size() < 2) return {};
  // round each pillar from its line straight up (+y), [0, 2 pi): with how often that line was passed it is the whole angle
  const auto round = [&](const size_t n, const double x, const double y) {
    const double a = std::atan2(y - pillars[n].y, x - pillars[n].x) - M_PI / 2;
    return a - TURN * std::floor(a / TURN);
  };
  std::vector<double> lo(N, 1e9), hi(N, -1e9), own(N);  // of the drone while it inspects, seen from where the robot begins
  for (size_t n = 0; n < N; ++n) {
    double w = pillars[n].turn + std::remainder(round(n, start[0], start[1]) - round(n, cx(from % nx), cy(from / nx)), TURN);
    for (size_t k = 0; k < flight.size(); ++k) {
      if (k) w += std::remainder(round(n, flight[k].x, flight[k].y) - round(n, flight[k - 1].x, flight[k - 1].y), TURN);
      if (k >= std::min(begin, flight.size() - 1)) {
        lo[n] = std::min(lo[n], w);
        hi[n] = std::max(hi[n], w);
      }
    }
    own[n] = round(n, cx(to % nx), cy(to / nx)) - round(n, cx(from % nx), cy(from / nx));
  }
  // passed: 4 bits per pillar, 8 = never
  const auto count = [](const uint64_t s, const size_t n) { return int(s >> (4 * n) & 15) - 8; };
  const auto winds = [&](const uint64_t s) {
    double w = 0;
    for (size_t n = 0; n < N; ++n) {
      const double r = own[n] + TURN * count(s, n);
      w = std::max({w, std::abs(lo[n] - r), std::abs(hi[n] - r)});
    }
    return w;
  };
  uint64_t none = 0;
  for (size_t n = 0; n < N; ++n) none |= uint64_t(8) << (4 * n);
  struct Node { int at; uint64_t side; float g; int back; };
  std::vector<Node> pool{{from, none, 0.F, -1}};
  std::vector<std::unordered_map<uint64_t, float>> seen(size_t(nx) * ny);
  seen[from][none] = 0;
  using Q = std::pair<float, int>;
  std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
  q.push({0.F, 0});
  int best = -1;
  double least = 1e9, winding = 0;
  while (!q.empty() && pool.size() < MAX) {
    const int n = q.top().second;
    const float key = q.top().first;
    q.pop();
    const Node a = pool[n];
    if (a.g > seen[a.at][a.side] + 1e-4F) continue;
    if (key > least) break;
    if (a.at == to) {
      const double w = winds(a.side);
      if (const double c = a.g + worth * std::max(0., w - most); c < least) {
        least = c;
        winding = w;
        best = n;
      }
      continue;
    }
    const int i = a.at % nx, j = a.at / nx;
    for (int u = -1; u <= 1; ++u) for (int v = -1; v <= 1; ++v) {
      const int I = i + u, J = j + v;
      if ((!u && !v) || I < 0 || J < 0 || I >= nx || J >= ny) continue;
      const float r = floor.at(cx(I), cy(J));
      if (r < room) continue;
      uint64_t s = a.side;
      bool ok = true;
      if (u) for (size_t k = 0; k < N; ++k) {
        const bool l0 = cx(i) < pillars[k].x, l1 = cx(I) < pillars[k].x;
        if (l0 == l1 || cy(j) + cy(J) < 2 * pillars[k].y) continue;
        const int c = count(s, k) + (l1 ? 1 : -1);
        if (std::abs(c) > 2) ok = false; else s += (l1 ? uint64_t(1) : ~uint64_t(0)) << (4 * k);
      }
      if (!ok) continue;
      const float g = a.g + float(cell * std::hypot(u, v) * (1. + .6 * std::max(0., room + .5 - r)));
      auto & o = seen[size_t(J) * nx + I];
      const auto it = o.find(s);
      if (it != o.end() && it->second <= g + 1e-4F) continue;
      o[s] = g;
      pool.push_back({J * nx + I, s, g, n});
      q.push({float(g + std::hypot(cx(I) - cx(to % nx), cy(J) - cy(to / nx))), int(pool.size() - 1)});
    }
  }
  SideRoute r;
  r.winds = winding;
  for (int n = best; n >= 0; n = pool[n].back) r.way.push_back({cx(pool[n].at % nx), cy(pool[n].at / nx)});
  std::reverse(r.way.begin(), r.way.end());
  return r;
}

/// Only what is within `wide` metres of the way (and of its ends).
inline Grid2 corridor(const Grid2 & floor, const SideRoute & r, const double wide)
{
  auto f = floor;
  for (int j = 0; j < f.ny; ++j) for (int i = 0; i < f.nx; ++i) {
    auto & o = f.d[size_t(j) * f.nx + i];
    if (o <= 0) continue;
    const double x = f.x0 + (i + .5) * f.res, y = f.y0 + (j + .5) * f.res;
    double d = 1e9;
    for (const auto & c : r.way) d = std::min(d, (c[0] - x) * (c[0] - x) + (c[1] - y) * (c[1] - y));
    o = std::min(o, float(wide - std::sqrt(d)));
  }
  return f;
}
}  // namespace cable
