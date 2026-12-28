// Flight of the drone between two points through the mapped space, low enough to be over the robot.
#pragma once
#include "cable_path.hpp"  // same directory
#include <queue>

namespace cable
{
struct TransitParam { double z_min = 2.2, z_max = 3.6, z_like = 2.8, clear_min = .45, clear_like = 1.1, floor_like = .9, cell = .2, speed = .4, spacing = .25, w_off_floor = 3, z_over = 2.6, z_min_strict = 1.7, w_lane = 3.75; };      // z_min_strict: to pass below a beam, beside the robot then

class Transit
{
public:
  Transit(const Grid2 & floor, const Grid3 & space, const TransitParam & p = {}, const Lanes * lanes = nullptr) : f_(floor), s_(space), p_(p), lanes_(lanes) {}
  /// from a to b, both kept; `over`: the robot may be below the drone. Empty: no way.
  /// robot {x, y, yaw}: where it stands now; the drone rises beside it before it flies over it.
  std::vector<Drone> plan(const Drone & a, const Drone & b, const std::vector<double> & robot = {}, bool strict = false, bool tied = false, double extra = 0) const
  {
    const Param body; const auto gap = [&](double x, double y) { const double dx = x - robot[0], dy = y - robot[1], C = std::cos(robot[2]), S = std::sin(robot[2]), u = dx * C + dy * S, v = -dx * S + dy * C; return std::hypot(std::max({u - body.front, -body.rear - u, 0.}), std::max(std::abs(v) - body.half, 0.)); };
    const double keep = robot.size() == 3 && a.z < p_.z_over ? std::min(body.drone_min + .1, gap(a.x, a.y) - .1) : -1;
    const double c = p_.cell; const double x0 = f_.x0, y0 = f_.y0, z0 = .8; const int nx = f_.nx * f_.res / c, ny = f_.ny * f_.res / c, nz = (p_.z_max - z0) / c + 1; const size_t N = size_t(nx) * ny * nz;
    const auto id = [&](int i, int j, int k) { return (size_t(k) * ny + j) * nx + i; };
    const auto cell = [&](const Drone & d, int & i, int & j, int & k) { i = std::clamp(int((d.x - x0) / c), 0, nx - 1); j = std::clamp(int((d.y - y0) / c), 0, ny - 1); k = std::clamp(int((d.z - z0) / c), 0, nz - 1); };
    const double near_a = std::min(.38, s_.at(a.x, a.y, a.z) - .05), near_b = std::min(.38, s_.at(b.x, b.y, b.z) - .05); const Planner sight(f_, s_, body); int ai, aj, ak, bi, bj, bk; cell(a, ai, aj, ak); cell(b, bi, bj, bk);
    std::vector<float> g(N, 1e9F), w(N, -1.F); std::vector<int> from(N, -1); using Q = std::pair<float, int>; std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    const auto price = [&](int i, int j, int k) -> float {      // of one metre here; < 0: not allowed
      float & v = w[id(i, j, k)]; if (v > -1.F) return v;
      const double x = x0 + (i + .5) * c, y = y0 + (j + .5) * c, z = z0 + (k + .5) * c, r = s_.at(x, y, z), da = std::hypot(x - a.x, y - a.y, z - a.z), db = std::hypot(x - b.x, y - b.y, z - b.z), end = std::min(da, db);
      if (keep > 0 && z < p_.z_over + .1 && gap(x, y) < keep) return v = -.5F;
      if (tied) {      // the robot stands meanwhile: only where the cable stays free, better with some room
        const Drone d{x, y, z, 0}; const double l = sight.cable(robot[0], robot[1], robot[2], d); if (l < .2) return v = -.5F;
      }
      const double need = std::min(p_.clear_min, (da < db ? near_a : near_b) + .3 * end) + (end > .3 ? extra : 0.);         // the flights begin and end near what they inspect
      if (r < need || (end > 2.5 && z < (strict ? p_.z_min_strict : p_.z_min))) return v = -.5F;
      return v = 1 + 2 * std::max(0., p_.clear_like - r) + 1.5 * std::max(0., p_.floor_like - f_.at(x, y)) + (end > 2.5 && f_.at(x, y) < .35 ? p_.w_off_floor : 0) + (strict && end > 1.5 && f_.at(x, y) < .5 ? 300 : 0) + .4 * std::abs(z - p_.z_like); };   // off the floor the robot can not stay below
    g[id(ai, aj, ak)] = 0; q.push({0, int(id(ai, aj, ak))}); const int goal = id(bi, bj, bk);
    while (!q.empty()) {
      const auto [e, n] = q.top(); q.pop(); const int i = n % nx, j = n / nx % ny, k = n / nx / ny; const double h = c * std::hypot(i - bi, j - bj, k - bk); if (e > g[n] + h + 1e-3) continue; if (n == goal) break;
      for (int u = -1; u <= 1; ++u) for (int v = -1; v <= 1; ++v) for (int t = -1; t <= 1; ++t) {
        const int I = i + u, J = j + v, K = k + t; if ((!u && !v && !t) || I < 0 || J < 0 || K < 0 || I >= nx || J >= ny || K >= nz) continue;
        const float r = id(I, J, K) == size_t(goal) ? 1.F : price(I, J, K); if (r < 0) continue; const float m = g[n] + r * c * std::sqrt(float(u * u + v * v + t * t)) + (lanes_ && (u || v) ? float(p_.w_lane * c * std::hypot(u, v) * lanes_->off(x0 + (I + .5) * c, y0 + (J + .5) * c, std::atan2(double(v), double(u)))) : 0.F); const size_t o = id(I, J, K);
        if (m < g[o] - 1e-4F) { g[o] = m; from[o] = n; q.push({m + float(c * std::hypot(I - bi, J - bj, K - bk)), int(o)}); } }
    }
    if (g[goal] > 1e8F) return {};
    std::vector<Drone> P; for (int n = goal; n >= 0; n = from[n]) P.push_back({x0 + (n % nx + .5) * c, y0 + (n / nx % ny + .5) * c, z0 + (n / nx / ny + .5) * c, p_.speed}); std::reverse(P.begin(), P.end()); P.front() = {a.x, a.y, a.z, p_.speed}; P.back() = {b.x, b.y, b.z, p_.speed};
    const auto raw = P; std::vector<Drone> R; bool free = true;
    for (const int rounds : {12, 4, 1, 0}) {      // as smooth as it can be without cutting a corner
    P = raw;
    for (int r = 0; r < rounds; ++r) for (size_t i = 1; i + 1 < P.size(); ++i) { Drone m{(P[i - 1].x + 2 * P[i].x + P[i + 1].x) / 4, (P[i - 1].y + 2 * P[i].y + P[i + 1].y) / 4, (P[i - 1].z + 2 * P[i].z + P[i + 1].z) / 4, p_.speed}; if (s_.at(m.x, m.y, m.z) >= std::min<double>(p_.clear_min, s_.at(P[i].x, P[i].y, P[i].z))) P[i] = m; }
    R = {P[0]}; double left = p_.spacing;
    for (size_t i = 1; i < P.size(); ++i) { Drone o = P[i - 1]; for (double l; (l = std::hypot(P[i].x - o.x, P[i].y - o.y, P[i].z - o.z)) >= left; left = p_.spacing) { const double t = left / l; o = {o.x + t * (P[i].x - o.x), o.y + t * (P[i].y - o.y), o.z + t * (P[i].z - o.z), p_.speed}; R.push_back(o); if (left <= 0) break; } left -= std::hypot(P[i].x - o.x, P[i].y - o.y, P[i].z - o.z); }
    free = true; for (const auto & d : R) { const double da = std::hypot(d.x - a.x, d.y - a.y, d.z - a.z), db = std::hypot(d.x - b.x, d.y - b.y, d.z - b.z); free = free && s_.at(d.x, d.y, d.z) >= std::min(p_.clear_min, (da < db ? near_a : near_b) + .3 * std::min(da, db)) - .02; }
    if (free) break;
    }
    if (!free && extra <= 0) { auto q = plan(a, b, robot, strict, tied, .1); if (!q.empty()) return q; }      // between two cells it still came too near
    for (auto & d : R) d.over = d.z > p_.z_over;
    return R;
  }
  /// Other ways, for when the robot can not follow the direct one (0): first back over the robot (1), arriving from the
  /// side to which what is inspected is open (2), both (3), + 4: only where
  /// the robot can be too, + 8, + 16: arriving from the left or right of the open side. Empty: no such way. WAYS: the order to try them.
  /// + 32: over the place where the robot should be when the inspection begins (arrive): it can do all of it from there.
  static constexpr int WAYS[16] = {0, 1, 36, 37, 32, 33, 4, 5, 6, 7, 12, 20, 13, 21, 2, 3};
  std::vector<Drone> way(const Drone & a, const Drone & b, const std::vector<double> & robot, int way, const std::vector<double> & arrive = {}) const
  {
    std::vector<Drone> via{a};
    if (way & 1) via.push_back({robot[0], robot[1], p_.z_like, p_.speed});
    if (way & 26) { if (std::isnan(b.out)) return {}; const double o = b.out + (way & 8 ? .9 : way & 16 ? -.9 : 0), l = way & 2 ? 1.8 : 2.4; via.push_back({b.x + l * std::cos(o), b.y + l * std::sin(o), p_.z_like, p_.speed}); }
    if (way & 32) { if (arrive.size() != 3) return {}; via.push_back({arrive[0], arrive[1], p_.z_like, p_.speed}); }
    via.push_back(b); std::vector<Drone> r;
    for (size_t i = 1; i < via.size(); ++i) {
      if (i + 1 < via.size() && !make_free(via[i])) return {};
      const bool last = (way & 32) && i + 1 == via.size();      // the robot is where it should be: it stays, the drone goes straight there
      const auto q = plan(via[i - 1], via[i], last ? arrive : i == 1 ? robot : std::vector<double>{}, !last && (way & 4), last || (i == 1 && (way & 1))); if (q.empty()) return {};
      r.insert(r.end(), q.begin() + (i > 1 && q.size() > 1), q.end()); }
    return r;
  }
private:
  /// The nearest point with room for the drone, over floor of the robot: a beam may be right above.
  bool make_free(Drone & d) const
  {
    for (const bool low : {false, true}) for (double r = low ? 1.5 : 0; r < (low ? 2.8 : 2.1); r += .3) for (int k = 0; k < (r > 0 ? 16 : 1); ++k) {
      const double x = d.x + r * std::cos(k * M_PI / 8), y = d.y + r * std::sin(k * M_PI / 8);
      const double z = low ? 2. : d.z;      // low: beside the robot, not over it
      if (s_.at(x, y, z) >= p_.clear_min + (low ? .05 : .15) && f_.at(x, y) >= .35) { d.x = x; d.y = y; d.z = z; return true; } }
    return false;
  }
  const Grid2 & f_; const Grid3 & s_; TransitParam p_; const Lanes * lanes_;
};
}  // namespace cable
