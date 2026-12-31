// The drone flies to its next target on a way of its own that nobody here knows: the robot follows where the drone
// really is. A short plan again and again: from where the robot is to `distance` metres from the drone, with the same
// search as the plans of an inspection (turning radius, body, cable), the drone standing where it is now.
#pragma once
#include "cable_path.hpp"
#include "projection_path.hpp"
#include "side_route.hpp"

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
  double los = .15;       // part of the cost of the angle roller-drone (Param::los)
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
  // the drone is taken to stand still here: turning for its angle of this moment would be turning back a moment later
  p.w_los *= t.los;
  p.w_los_out *= t.los;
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

/// A target the robot does not go round (diam.txt): from where it is straight to that one place, then it stands.
/// Point to point, nothing of the drone or the cable in it; every step may be driven at once (k = 0).
inline std::vector<Step> stand_plan(
  const Grid2 & floor, const Grid2 & things, const Grid3 & space, Param p, const TrailParam & t,
  const std::vector<double> & start, const int gear, const std::vector<double> & stand)
{
  const double far = std::hypot(stand[0] - start[0], stand[1] - start[1]);
  if (far < .3 && std::abs(std::remainder(start[2] - stand[2], 2 * M_PI)) < .4) return {{float(start[0]), float(start[1]), float(start[2]), 0, 1}};  // there already
  p.ignore_cable = true;
  p.w_dist = p.w_behind = p.w_side = 0;
  p.w_gear = t.w_gear;
  p.drone_min = p.cable_never = -1e9;
  p.reach_check = false;
  p.reach = std::max(7.5, far + 3.);
  const Drone d{stand[0], stand[1], 2.8, .3, NAN, true};
  std::vector<Step> best;
  double off = 1e9;
  for (const bool outside : {false, true}) {
    for (const double width : {250., 800.}) {
      Planner q(floor, space, p);
      q.start_gear = gear;
      q.start_other = t.w_gear;
      q.stand_at(stand);
      q.beam(width);
      const double way = q.to_stand(start[0], start[1], start[2]);
      if (outside) {
        q.things = &things;
        q.outside = 40.;
      }
      try {
        auto r = q.search(std::vector<Drone>(std::clamp(int(way * 1.3 / p.step) + 30, 30, 160), d), start, {stand[0], stand[1], stand[2], 1.});
        const double o = std::hypot(r.back().x - stand[0], r.back().y - stand[1]) + .5 * std::abs(std::remainder(r.back().yaw - stand[2], 2 * M_PI));
        if (o < off - .1) {
          off = o;
          best = std::move(r);
        }
      } catch (const std::runtime_error &) {
      }
      if (off < .5) break;
    }
    if (off < 1.) break;
  }
  for (auto & e : best) e.k = 0;
  return best;
}

/// [rad] the most the cable is wound round it from when the inspection begins, the robot standing there already.
inline double stand_winds(const Round & c, const std::vector<Step> & r, const std::vector<Drone> & flight, const size_t begin)
{
  const auto by = [&c](const auto & a, const auto & b) { return std::remainder(std::atan2(b.y - c.y, b.x - c.x) - std::atan2(a.y - c.y, a.x - c.x), 2 * M_PI); };
  double w = c.turn, most = 0;
  for (size_t i = 1; i < r.size(); ++i) w -= by(r[i - 1], r[i]);
  for (size_t i = 1; i < flight.size(); ++i) {
    w += by(flight[i - 1], flight[i]);
    if (i >= begin) most = std::max(most, std::abs(w));
  }
  return most;
}
/// stand_plan on that side of the pillars (the one it leaves and the one it goes to) on which the cable is wound round none of them.
inline std::vector<Step> stand_plan_round(
  const Grid2 & floor, const Grid2 & things, const Grid3 & space, const Param & p, const TrailParam & t, const std::vector<double> & start,
  const int gear, const std::vector<double> & stand, const std::vector<Round> & pillars, const std::vector<Drone> & flight, const size_t begin)
{
  std::vector<Step> best;
  double least = 1e9;
  auto f = floor;
  for (int n = 0; n < 4; ++n) {
    auto a = stand_plan(f, things, space, p, t, start, gear, stand);
    if (a.empty() || (n && std::hypot(a.back().x - stand[0], a.back().y - stand[1]) > 1.)) break;
    double most = 0;
    const Round * c = nullptr;
    for (const auto & q : pillars) if (const double w = stand_winds(q, a, flight, begin); w > most) { most = w; c = &q; }
    if (most < least - .5) {
      least = most;
      best = a;
    }
    if (most < 3.7 || a.size() < 2 || !c) break;
    // the way it took is shut: a wall from the pillar through the middle of its way round it
    const auto by = [&](const size_t i) { return std::remainder(std::atan2(a[i].y - c->y, a[i].x - c->x) - std::atan2(a[i - 1].y - c->y, a[i - 1].x - c->x), 2 * M_PI); };
    double all = 0, half = 0;
    for (size_t i = 1; i < a.size(); ++i) all += by(i);
    size_t m = 1;
    for (; m < a.size() && std::abs(half) < std::abs(all) / 2; ++m) half += by(m);
    const double w = std::atan2(a[m - 1].y - c->y, a[m - 1].x - c->x), ux = std::cos(w), uy = std::sin(w);
    for (int j = 0; j < f.ny; ++j) for (int i = 0; i < f.nx; ++i) {
      const double x = f.x0 + (i + .5) * f.res - c->x, y = f.y0 + (j + .5) * f.res - c->y, l = std::clamp(x * ux + y * uy, 0., 9.), d = std::hypot(x - l * ux, y - l * uy);
      auto & o = f.d[size_t(j) * f.nx + i];
      o = std::min(o, float(d - .1));
    }
  }
  return best;
}

/// The same target, but the robot follows the drone on its way there as always (cable, distance, never ahead of it) and only
/// at the end, `ahead` metres of flight before the inspection begins, goes to its place. Empty: no such way, or it does not get there.
inline std::vector<Step> stand_follow(
  const Grid2 & floor, const Grid2 & things, const Grid3 & space, Param p, const TrailParam & t, const std::vector<double> & start, const int gear,
  const std::vector<double> & stand, const std::vector<Round> & pillars, const std::vector<Drone> & flight, const size_t begin, const double deadline = 0.)
{
  if (flight.size() < 2 || begin < 2) return {};
  p.dist_like = t.distance;
  p.w_gear = t.w_gear;
  p.w_behind = 0;
  p.reach_check = false;
  p.drone_min = p.cable_never = -1e9;
  p.reach = std::max(9., std::hypot(flight[0].x - start[0], flight[0].y - start[1]) + 3.);
  const std::vector<Drone> D(flight.begin(), flight.begin() + std::min(flight.size(), begin + 12));  // then it stands
  std::vector<Step> best;
  double least = 1e9;
  for (const double ahead : {4., 7.}) {
    for (const double width : {150., 400.}) {
      size_t from = begin;
      for (double l = 0; from > 0 && l < ahead; --from) l += std::hypot(D[from].x - D[from - 1].x, D[from].y - D[from - 1].y, D[from].z - D[from - 1].z);
      Planner q(floor, space, p);
      q.deadline = deadline;
      q.start_gear = gear;
      q.start_other = t.w_gear;
      q.stand_after(stand, from, begin);
      q.beam(width);
      if (q.body(start[0], start[1], start[2]) < .06) {
        q.things = &things;
        q.outside = 40.;
      }
      std::vector<Step> r;
      try {
        r = q.search(D, start, {stand[0], stand[1], stand[2], 1.});
      } catch (const std::runtime_error &) {
        continue;
      }
      const double off = std::hypot(r.back().x - stand[0], r.back().y - stand[1]) + .5 * std::abs(std::remainder(r.back().yaw - stand[2], 2 * M_PI));
      double most = 0;  // the winding while both move, not only at the end
      for (const auto & c : pillars) {
        const auto at = [&c](const double x, const double y) { return std::atan2(y - c.y, x - c.x); };
        double w = c.turn, a = at(r[0].x, r[0].y), b = at(flight[0].x, flight[0].y);
        size_t m = 0;
        for (size_t k = 0; k < flight.size(); ++k) {
          for (; m < r.size() && r[m].k <= int(k); ++m) {
            const double n = at(r[m].x, r[m].y);
            w -= std::remainder(n - a, 2 * M_PI);
            a = n;
          }
          const double n = at(flight[k].x, flight[k].y);
          w += std::remainder(n - b, 2 * M_PI);
          b = n;
          most = std::max(most, std::abs(w));
        }
      }
      const double bad = std::max(0., off - .4) + 3. * std::max(0., most - 3.7);
      if (bad < least - .05) {
        least = bad;
        best = std::move(r);
      }
      if (least <= 0.) return best;
    }
  }
  return least < 1. ? best : std::vector<Step>{};
}

/// The whole way of the drone to a target where the robot stands in one place, as guessed, and the inspection there. The robot passes the pillars
/// on the side of the drone (side_route), as far as its place there allows. Empty: it does not get there.
inline std::vector<Step> stand_travel(
  const Grid2 & floor, const Grid2 & things, const Grid3 & space, Param p, const TrailParam & t, const std::vector<double> & start, const int gear,
  const std::vector<double> & stand, const std::vector<Round> & pillars, const std::vector<Drone> & flight, const size_t begin, const double deadline,
  double * wound = nullptr)
{
  if (flight.size() < 2 || begin < 2) return {};
  p.dist_like = t.distance;
  p.w_gear = t.w_gear;
  p.w_behind = 0;
  p.reach_check = false;
  p.drone_min = p.cable_never = -1e9;
  p.reach = std::max(9., std::hypot(flight[0].x - start[0], flight[0].y - start[1]) + 3.);
  const auto side = side_route(floor, p.half + .1, {start[0], start[1]}, {stand[0], stand[1]}, pillars, flight, begin);
  if (wound) *wound = side.winds;
  if (side.way.empty()) return {};
  double length = 0;
  for (size_t i = 1; i < side.way.size(); ++i) length += std::hypot(side.way[i][0] - side.way[i - 1][0], side.way[i][1] - side.way[i - 1][1]);
  const size_t after = 40 + size_t(std::max(0., 1.2 * length / p.step - double(begin)));  // a longer way than that of the drone: it gets there while the drone inspects already
  const std::vector<Drone> D(flight.begin(), flight.begin() + std::min(flight.size(), begin + std::min<size_t>(after, 140)));
  size_t from = begin;
  for (double l = 0; from > 0 && l < 4.; --from) l += std::hypot(D[from].x - D[from - 1].x, D[from].y - D[from - 1].y, D[from].z - D[from - 1].z);
  std::vector<Step> best;
  double least = 1e9;
  // near the drone all the way; only when it does not get there so, being far away counts less
  for (const auto & [wide, near] : {std::pair{2.2, 1.}, {2.2, .4}, {3.2, .12}}) {
    const auto f = corridor(floor, side, wide);
    Planner q(f, space, p);
    q.deadline = deadline;
    q.start_gear = gear;
    q.start_other = t.w_gear;
    q.stand_after(stand, from, begin);
    q.beam(200.);
    q.travel = begin;
    q.travel_dist = near;
    q.w_pace = 6.;
    q.pace.assign(begin, 3.);
    for (size_t i = begin - 1; i-- > 0;) q.pace[i] = q.pace[i + 1] + std::hypot(D[i + 1].x - D[i].x, D[i + 1].y - D[i].y);
    if (q.body(start[0], start[1], start[2]) < .06) {
      q.things = &things;
      q.outside = 40.;
    }
    std::vector<Step> r;
    try {
      r = q.search(D, start, {stand[0], stand[1], stand[2], 1.});
    } catch (const std::runtime_error &) {
      continue;
    }
    const double off = std::hypot(r.back().x - stand[0], r.back().y - stand[1]) + .5 * std::abs(std::remainder(r.back().yaw - stand[2], 2 * M_PI));
    if (off < least - .05) {
      least = off;
      best = std::move(r);
    }
    if (least < 1.) break;
  }
  return least < 1. ? best : std::vector<Step>{};
}
}  // namespace cable
