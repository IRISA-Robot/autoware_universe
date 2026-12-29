// The small area of a target: the body of the robot stays inside it while the drone inspects that target.
// polygon_target.json: {"TARGET": {"polygon": [[x, y], ...]}, ...}. A target that is not in it has none.
#pragma once
#include "cable_path.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace cable
{
struct TargetArea
{
  std::vector<std::array<double, 2>> polygon;
  Grid2 edge{};  // [m] to the edge: positive inside, negative outside; only around the polygon

  static TargetArea make(const std::vector<std::array<double, 2>> & q)
  {
    constexpr double RES = 0.05;
    constexpr double AROUND = 3.0;
    TargetArea a;
    a.polygon = q;
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9, twice = 0.0;
    for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++) {
      if (!std::isfinite(q[i][0]) || !std::isfinite(q[i][1])) throw std::runtime_error("a corner is no number");
      x0 = std::min(x0, q[i][0]);
      y0 = std::min(y0, q[i][1]);
      x1 = std::max(x1, q[i][0]);
      y1 = std::max(y1, q[i][1]);
      twice += q[j][0] * q[i][1] - q[i][0] * q[j][1];
    }
    if (q.size() < 3 || std::abs(twice) < 2.0) throw std::runtime_error("the polygon is too small");
    if (x1 - x0 > 200.0 || y1 - y0 > 200.0) throw std::runtime_error("the polygon is too large");
    auto & g = a.edge;
    g = {x0 - AROUND, y0 - AROUND, RES, static_cast<int>((x1 - x0 + 2 * AROUND) / RES) + 1,
         static_cast<int>((y1 - y0 + 2 * AROUND) / RES) + 1, {}};
    g.d.resize(size_t(g.nx) * g.ny);
    for (int n = 0; n < g.ny; ++n) {
      for (int m = 0; m < g.nx; ++m) {
        const double x = g.x0 + (m + 0.5) * RES, y = g.y0 + (n + 0.5) * RES;
        double best = 1e18;
        bool in = false;
        for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++) {
          const double ax = q[j][0], ay = q[j][1], bx = q[i][0] - ax, by = q[i][1] - ay;
          const double l = bx * bx + by * by;
          const double t = l > 0.0 ? std::clamp(((x - ax) * bx + (y - ay) * by) / l, 0.0, 1.0) : 0.0;
          const double dx = x - ax - t * bx, dy = y - ay - t * by;
          best = std::min(best, dx * dx + dy * dy);
          if ((q[i][1] > y) != (ay > y) && x < (ax - q[i][0]) * (y - q[i][1]) / (ay - q[i][1]) + q[i][0]) in = !in;
        }
        g.d[size_t(n) * g.nx + m] = static_cast<float>(in ? std::sqrt(best) : -std::sqrt(best));
      }
    }
    return a;
  }
};

/// No such file: empty, every target has the whole area. A file that can not be used: throws, never half of it.
inline std::map<std::string, TargetArea> load_target_areas(const std::string & file)
{
  std::map<std::string, TargetArea> r;
  std::ifstream f(file);
  if (!f) return r;
  std::string name;
  try {
    const auto all = nlohmann::json::parse(f);
    if (!all.is_object()) throw std::runtime_error("not a list of targets");
    for (const auto & [key, value] : all.items()) {
      name = key;
      r[key] = TargetArea::make(value.at("polygon").get<std::vector<std::array<double, 2>>>());
    }
  } catch (const std::exception & e) {
    throw std::runtime_error(file + (name.empty() ? "" : ", " + name) + ": " + e.what());
  }
  return r;
}
}  // namespace cable
