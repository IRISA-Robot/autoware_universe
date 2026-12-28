// What the lidar sees now and the map does not know, as points on the floor. Everything here is taken as high as the
// ceiling: the cable is never led over a person.
#pragma once
#include "cable_path.hpp"

#include <map>
#include <utility>

namespace cable
{
class Obstacles
{
public:
  struct P { double x, y; };
  void clear() { cells_.clear(); points_.clear(); }
  void add(double x, double y, int weight = 1) { cells_[{int(std::floor(x / RES)), int(std::floor(y / RES))}] += weight; }
  /// Drops single points without a neighbour and what stands on something the map knows.
  void finish(const Grid2 & known)
  {
    points_.clear();
    for (const auto & [c, n] : cells_) {
      int around = 0; for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) { const auto it = cells_.find({c.first + i, c.second + j}); if (it != cells_.end()) around += it->second; }
      const P p{(c.first + .5) * RES, (c.second + .5) * RES}; if (around >= 3 && known.at(p.x, p.y) > .25) points_.push_back(p);
    }
  }
  const std::vector<P> & points() const { return points_; }
  double body(double x, double y, double a, const Param & p) const      // room beside the body, 0: touches
  {
    const double c = std::cos(a), s = std::sin(a); double m = 9;
    for (const auto & o : points_) { const double dx = o.x - x, dy = o.y - y, u = dx * c + dy * s, v = -dx * s + dy * c; m = std::min(m, std::hypot(std::max({u - p.front, -p.rear - u, 0.}), std::max(std::abs(v) - p.half, 0.))); }
    return m;
  }
  double line(double x, double y, double a, const Drone & d, const Param & p) const   // room beside the cable, seen from above
  {
    const double x0 = x - p.drum_back * std::cos(a), y0 = y - p.drum_back * std::sin(a), ux = d.x - x0, uy = d.y - y0, L = std::hypot(ux, uy); double m = 9; if (L < 2 * p.cable_end) return m;
    for (const auto & o : points_) { const double t = std::clamp(((o.x - x0) * ux + (o.y - y0) * uy) / (L * L), p.cable_end / L, 1 - p.cable_end / L); m = std::min(m, std::hypot(x0 + t * ux - o.x, y0 + t * uy - o.y)); }
    return m;
  }
  double near(double x, double y) const { double m = 9; for (const auto & o : points_) m = std::min(m, std::hypot(o.x - x, o.y - y)); return m; }
  /// The maps with the obstacles in them, for a new plan; grown, so that what is planned also passes the check while driving.
  void put_into(Grid2 & f, Grid3 & s, double grow) const
  {
    const double R = 1.0;
    for (const auto & o : points_) {
      const int r = R / f.res, ci = (o.x - f.x0) / f.res, cj = (o.y - f.y0) / f.res;
      for (int j = std::max(cj - r, 0); j <= std::min(cj + r, f.ny - 1); ++j) for (int i = std::max(ci - r, 0); i <= std::min(ci + r, f.nx - 1); ++i) { float & v = f.d[size_t(j) * f.nx + i]; v = std::min<float>(v, std::max(0., std::hypot(f.x0 + (i + .5) * f.res - o.x, f.y0 + (j + .5) * f.res - o.y) - RES / 2 - grow)); }
      const int q = R / s.res, di = (o.x - s.x0) / s.res, dj = (o.y - s.y0) / s.res;
      for (int j = std::max(dj - q, 0); j <= std::min(dj + q, s.ny - 1); ++j) for (int i = std::max(di - q, 0); i <= std::min(di + q, s.nx - 1); ++i) { const float e = std::max(0., std::hypot(s.x0 + (i + .5) * s.res - o.x, s.y0 + (j + .5) * s.res - o.y) - RES / 2 - grow); for (int k = 0; k < s.nz; ++k) { float & v = s.d[(size_t(k) * s.ny + j) * s.nx + i]; v = std::min(v, e); } }
    }
  }
private:
  static constexpr double RES = .1;
  std::map<std::pair<int, int>, int> cells_; std::vector<P> points_;
};
}  // namespace cable
