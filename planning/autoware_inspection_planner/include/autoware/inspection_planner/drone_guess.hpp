// The way the drone will take to a point when it finds its way itself (an interruption, back to the main path). Its planner
// takes the shortest safe way: search on a grid, pulled tight. The same is done here on the map of the robot, to know
// beforehand where it will fly. It is only a guess: the robot looks at where the drone really is all the time.
#pragma once
#include "cable_path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

namespace cable
{
struct GuessParam
{
  double body = .275;                         // [m] radius of the drone
  std::vector<double> room{.20, .15, .10};    // [m] beside it: the widest that fits
  double longer = 1.0;                        // [m] a wider way may be this much longer
  double low = .8, high = 3.6;                // [m] heights it may fly at
  double cable = 1.5, cable_room = .2;        // [m] its cable hangs down: nothing higher than this below it
  double cell = .1, margin = 5., spacing = .25, speed = .3;
};

class DroneGuess
{
public:
  DroneGuess(const Grid3 & space, const GuessParam & p = {}) : s_(space), p_(p) {}

  /// a and b are kept, a sample every `spacing`. Empty: no way found.
  std::vector<Drone> way(const Drone & a, const Drone & b)
  {
    std::vector<Drone> narrow, best;
    for (auto r = p_.room.rbegin(); r != p_.room.rend(); ++r) {  // from the narrowest: the others are measured against it
      const auto w = find(a, b, p_.body + *r);
      if (w.empty()) {
        if (narrow.empty()) continue;
        break;
      }
      if (narrow.empty()) narrow = w;
      if (length(w) <= length(narrow) + p_.longer) best = w;
    }
    return samples(best);
  }

  static double length(const std::vector<Drone> & w)
  {
    double l = 0;
    for (size_t i = 1; i < w.size(); ++i) l += far(w[i - 1], w[i]);
    return l;
  }

private:
  static double far(const Drone & a, const Drone & b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)); }

  /// The drone may not be higher than this here, else its cable hangs over something.
  double top(const double x, const double y) const
  {
    for (double z = p_.cable; z < p_.high; z += .1) if (s_.at(x, y, z) < p_.cable_room) return z;
    return 9.;
  }
  bool free(const Drone & d, const double need, const Drone & a, const Drone & b) const
  {
    const double end = std::min(far(d, a), far(d, b));
    const double here = end < .6 ? std::min(need, std::min(s_.at(a.x, a.y, a.z), s_.at(b.x, b.y, b.z)) - .05 + .3 * end) : need;  // it begins and ends near what it inspects
    return s_.at(d.x, d.y, d.z) >= here && (end < .3 || d.z < top(d.x, d.y));
  }
  bool free(const Drone & u, const Drone & v, const double need, const Drone & a, const Drone & b) const
  {
    const int n = std::max(1, int(far(u, v) / .05));
    for (int i = 0; i <= n; ++i) {
      const double t = double(i) / n;
      if (!free({u.x + t * (v.x - u.x), u.y + t * (v.y - u.y), u.z + t * (v.z - u.z), 0.}, need - .02, a, b)) return false;
    }
    return true;
  }

  std::vector<Drone> find(const Drone & a, const Drone & b, const double need) const
  {
    if (free(a, b, need, a, b)) return {a, b};
    const double c = p_.cell, x0 = std::min(a.x, b.x) - p_.margin, y0 = std::min(a.y, b.y) - p_.margin, z0 = std::min({p_.low, a.z, b.z});
    const int nx = int((std::max(a.x, b.x) + p_.margin - x0) / c) + 1, ny = int((std::max(a.y, b.y) + p_.margin - y0) / c) + 1, nz = int((std::max({p_.high, a.z, b.z}) - z0) / c) + 1;
    const auto id = [&](const int i, const int j, const int k) { return (size_t(j) * nx + i) * nz + k; };
    const auto at = [&](const size_t n) { return Drone{x0 + (int(n / nz) % nx) * c, y0 + (int(n / nz) / nx) * c, z0 + int(n % nz) * c, 0.}; };
    const auto cell = [&](const Drone & d) { return id(std::lround((d.x - x0) / c), std::lround((d.y - y0) / c), std::clamp<int>(std::lround((d.z - z0) / c), 0, nz - 1)); };
    const size_t N = size_t(nx) * ny * nz, from = cell(a), to = cell(b);
    std::vector<float> g(N, 1e9F), tops(size_t(nx) * ny, -1.F);
    std::vector<int> back(N, -1);
    std::vector<int8_t> ok(N, -1);
    const auto open = [&](const int i, const int j, const int k) {
      const size_t n = id(i, j, k);
      if (n == from || n == to) return true;
      if (ok[n] < 0) {
        const auto d = at(n);
        const double end = std::min(far(d, a), far(d, b));
        if (end < .6) {
          ok[n] = free(d, need, a, b);
        } else {
          auto & t = tops[size_t(j) * nx + i];
          if (t < 0) t = top(d.x, d.y);
          ok[n] = d.z < t && s_.at(d.x, d.y, d.z) >= need;
        }
      }
      return ok[n] == 1;
    };
    const auto left = [&](const size_t n) {  // over the edges of the grid, in free space
      const auto d = at(n);
      double e[3] = {std::abs(d.x - b.x), std::abs(d.y - b.y), std::abs(d.z - b.z)};
      std::sort(e, e + 3);
      return .999 * (e[0] * (std::sqrt(3.) - std::sqrt(2.)) + e[1] * (std::sqrt(2.) - 1.) + e[2]);
    };
    using Q = std::pair<float, size_t>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    std::vector<bool> done(N, false);
    g[from] = 0;
    q.push({0.F, from});
    while (!q.empty()) {
      const size_t n = q.top().second;
      q.pop();
      if (done[n]) continue;
      done[n] = true;
      if (n == to) break;
      const int k = n % nz, i = int(n / nz) % nx, j = int(n / nz) / nx;
      for (int m = 0; m < 27; ++m) {
        const int u = m / 9 - 1, v = m / 3 % 3 - 1, w = m % 3 - 1, I = i + u, J = j + v, K = k + w;
        if (m == 13 || I < 0 || J < 0 || K < 0 || I >= nx || J >= ny || K >= nz) continue;
        const size_t o = id(I, J, K);
        const float e = g[n] + float(c * std::sqrt(double(u * u + v * v + w * w)));
        if (e >= g[o] - 1e-5F || done[o] || !open(I, J, K)) continue;
        g[o] = e;
        back[o] = int(n);
        q.push({float(e + left(o)), o});
      }
    }
    if (g[to] > 1e8F) return {};
    std::vector<Drone> w;
    for (int n = int(to); n >= 0; n = back[n]) w.push_back(at(n));
    std::reverse(w.begin(), w.end());
    w.front() = a;
    w.back() = b;
    for (int round = 0; round < 3; ++round) {  // pulled tight
      if (round) w = dense(w);
      std::vector<Drone> r{w[0]};
      for (size_t i = 0; i + 1 < w.size();) {
        size_t good = i + 1, step = 2;
        while (good + 1 < w.size()) {
          const size_t j = std::min(i + step, w.size() - 1);
          if (!free(w[i], w[j], need, a, b)) break;
          good = j;
          step *= 2;
        }
        size_t hi = std::min(i + step, w.size() - 1);
        while (hi > good + 1) {
          const size_t mid = (good + hi) / 2;
          (free(w[i], w[mid], need, a, b) ? good : hi) = mid;
        }
        r.push_back(w[good]);
        i = good;
      }
      w = r;
    }
    return w;
  }
  std::vector<Drone> dense(const std::vector<Drone> & w) const
  {
    std::vector<Drone> r{w[0]};
    for (size_t i = 1; i < w.size(); ++i) {
      const int n = std::max(1, int(std::ceil(far(w[i - 1], w[i]) / p_.cell)));
      for (int k = 1; k <= n; ++k) {
        const double t = double(k) / n;
        r.push_back({w[i - 1].x + t * (w[i].x - w[i - 1].x), w[i - 1].y + t * (w[i].y - w[i - 1].y), w[i - 1].z + t * (w[i].z - w[i - 1].z), p_.speed});
      }
    }
    return r;
  }
  std::vector<Drone> samples(const std::vector<Drone> & w) const
  {
    if (w.size() < 2) return {};
    std::vector<Drone> r;
    const double all = length(w);
    const int n = std::max(1, int(std::lround(all / p_.spacing)));
    double s = 0;
    size_t i = 1;
    for (int k = 0; k <= n; ++k) {
      const double want = all * k / n;
      while (i + 1 < w.size() && s + far(w[i - 1], w[i]) < want) {
        s += far(w[i - 1], w[i]);
        ++i;
      }
      const double l = far(w[i - 1], w[i]), t = l > 1e-9 ? std::clamp((want - s) / l, 0., 1.) : 0.;
      r.push_back({w[i - 1].x + t * (w[i].x - w[i - 1].x), w[i - 1].y + t * (w[i].y - w[i - 1].y), w[i - 1].z + t * (w[i].z - w[i - 1].z), p_.speed});
      r.back().over = r.back().z > 2.6;
    }
    return r;
  }
  const Grid3 & s_;
  GuessParam p_;
};
}  // namespace cable
