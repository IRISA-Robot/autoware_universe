// The drone flies to its next target on a way of its own that nobody here knows: the robot follows where the drone
// really is. A short plan again and again: from where the robot is to `distance` metres from the drone, with the same
// search as the plans of an inspection (turning radius, body, cable), the drone standing where it is now.
#pragma once
#include "cable_path.hpp"
#include "projection_path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace cable
{
struct TrailParam
{
  double distance = 2.5;  // [m] middle of the body to the drone, seen from above
  double w_gear = 25.;    // a gear change; the plan of an inspection has 40
  int most = 90;          // samples (steps of the robot) at most
};

/// Empty or one step: it stands. Never throws for a robot outside of the area.
inline std::vector<Step> trail_plan(
  const Grid2 & floor, const Grid2 & things, const Grid3 & space, Param p, const TrailParam & t, const Drone & drone,
  const std::vector<double> & start, const int gear, const std::array<double, 2> * via = nullptr)  // via: first there, round a pillar
{
  const double away = std::hypot(drone.x - start[0], drone.y - start[1]);
  // how long the way is, around what is in between
  double way = away;
  std::vector<std::pair<double, double>> between;  // that way, points
  const ProjectionPath grid{floor, p.half};
  int ai, aj, bi, bj;
  if (grid.snap(start[0], start[1], ai, aj, 3.) && grid.snap(drone.x, drone.y, bi, bj, 8.)) {
    const auto w = grid.way(ai, aj, bi, bj);
    double l = 0;
    int i = ai, j = aj;
    for (const auto & c : w) {
      if (w.size() == 1) {  // straight and free: points on it too
        const int n = std::max(1, int(std::hypot(c.first - i, c.second - j) * floor.res / .3));
        for (int m = 1; m < n; ++m) between.push_back({grid.cx(i + (c.first - i) * m / n), grid.cy(j + (c.second - j) * m / n)});
      }
      l += std::hypot(c.first - i, c.second - j) * floor.res;
      i = c.first;
      j = c.second;
      between.push_back({grid.cx(i), grid.cy(j)});
    }
    way = std::max(way, l);
  }
  p.dist_like = t.distance;
  // a sample in which the robot moves counts the distance twice: far away that alone was more than the beam and it stood still
  const double over = std::max(.1, away - t.distance);
  p.w_dist = std::min(p.w_dist, 40. / (over * over));
  p.reach_check = false;
  p.reach = std::max(7.5, away + 3.);
  p.w_behind = 0;
  p.w_gear = t.w_gear;
  p.drone_min = -1e9;
  p.cable_never = -1e9;
  Drone d = drone;
  d.v = .3;
  d.out = NAN;
  d.over = true;
  const int n = std::clamp(int(way / p.step) + 8, 12, t.most);
  const std::vector<Drone> D(n, d);
  Planner q(floor, space, p);
  q.outside = 40.;
  q.start_gear = gear;
  q.start_other = t.w_gear;
  const auto left = [&](const Step & e) { return std::hypot(drone.x - e.x, drone.y - e.y); };
  const auto no_nearer = [&](const std::vector<Step> & r) { return away > t.distance + 1. && (r.empty() || left(r.back()) > away - .5); };
  // In the area. Where it stands outside, or can not get away from its very edge: also over the edge, around the things of the map.
  std::vector<Step> r;
  bool out = !via && q.body(start[0], start[1], start[2]) < 0.;
  while (!via) {
    q.things = out ? &things : nullptr;
    try {
      r = q.search(D, start, {});
    } catch (const std::runtime_error &) {
      r.clear();
    }
    if (out || !no_nearer(r)) break;
    out = true;
  }
  // Something is in between and it does not come nearer: first a few metres along the way around it, the cable not asked.
  if (via || (no_nearer(r) && between.size() > 2)) {
    auto to = via ? std::pair{(*via)[0], (*via)[1]} : between.back();
    double l = 0;
    for (size_t i = 1; !via && i < between.size(); ++i) {
      l += std::hypot(between[i].first - between[i - 1].first, between[i].second - between[i - 1].second);
      if (l > 4.) {
        to = between[i];
        break;
      }
    }
    Param c = p;
    c.ignore_cable = true;
    c.dist_like = .5;
    const double far = std::max(1., std::hypot(to.first - start[0], to.second - start[1]));
    c.w_dist = std::min(2.5, 40. / (far * far));
    Drone v = d;
    v.x = to.first;
    v.y = to.second;
    Planner u(floor, space, c);
    u.things = &things;
    u.outside = 40.;
    u.start_gear = gear;
    u.start_other = t.w_gear;
    try {
      r = u.search(std::vector<Drone>(24, v), start, {});
    } catch (const std::runtime_error &) {
      r.clear();
    }
    double driven = 0;
    for (size_t i = 1; i < r.size(); ++i) driven += std::hypot(r[i].x - r[i - 1].x, r[i].y - r[i - 1].y);
    if (driven < .3) {  // the last one: along the cells, no turning radius
      for (const double room : {p.half, .2}) {
        r = ProjectionPath{floor, room}.plan({v}, start);
        if (r.size() > 2) break;
      }
    }
  }
  for (auto & e : r) e.k = 0;
  return r;
}
}  // namespace cable
