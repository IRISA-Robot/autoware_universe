// Path of a robot that carries the cable drum of a drone, for a flight that is known beforehand.
// Search over (progress of the drone, pose of the robot, gear): cheapest way to drive while the straight line from the
// drum to the drone never touches anything. It is checked against the drone before and after every step, so the line
// never sweeps through an obstacle either: a taut cable cannot be wound around a pillar.
#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <fstream>
#include <cstdint>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

namespace cable
{
struct Grid2 { double x0, y0, res; int nx, ny; std::vector<float> d;   // distance to the nearest obstacle [m]
  float at(double x, double y) const { const int i = std::floor((x - x0) / res), j = std::floor((y - y0) / res); return i < 0 || j < 0 || i >= nx || j >= ny ? 0.F : d[size_t(j) * nx + i]; } };
struct Grid3 { double x0, y0, z0, res; int nx, ny, nz; std::vector<float> d;
  float at(double x, double y, double z) const { const int i = std::floor((x - x0) / res), j = std::floor((y - y0) / res), k = std::floor((z - z0) / res); return i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz ? 9.F : d[(size_t(k) * ny + j) * nx + i]; } };
struct Lanes      // along which axes the lanelets run here, one bit per 15 degrees; either way is the same. Empty or no lanelet: free
{
  double x0 = 0, y0 = 0, res = 1; int nx = 0, ny = 0; std::vector<uint16_t> d;
  /// 0: along one of them, 1: across
  float off(double x, double y, double a) const
  {
    const int i = std::floor((x - x0) / res), j = std::floor((y - y0) / res); if (i < 0 || j < 0 || i >= nx || j >= ny) return 0;
    const unsigned m = d[size_t(j) * nx + i]; if (!m) return 0;
    const int b = int(std::floor(a / M_PI * 12 + 1200)) % 12; static const float S[7] = {0, .067F, .25F, .5F, .75F, .933F, 1};
    for (int k = 0; k < 7; ++k) if ((m >> ((b + k) % 12) & 1) || (m >> ((b + 12 - k) % 12) & 1)) return S[k];
    return 0;
  }
  static Lanes load(const std::string & file)
  {
    Lanes l; std::ifstream f(file, std::ios::binary); double h[3]; int32_t m[2]; if (!f.read((char *)h, 24) || !f.read((char *)m, 8)) return l;
    l.x0 = h[0]; l.y0 = h[1]; l.res = h[2]; l.d.resize(size_t(m[0]) * m[1]); if (f.read((char *)l.d.data(), l.d.size() * 2)) { l.nx = m[0]; l.ny = m[1]; } return l;
  }
};
struct Drone { double x, y, z, v; double out = NAN; bool over = false; };      // out: direction away from what it inspects [rad], the robot belongs on that side; over: the robot may be below it
struct Step { float x, y, yaw; int k; int8_t gear; };      // k: sample of the flight for which it holds

// Of this robot, set once by the node at its start: every Param made afterwards has them (2027-01-01, the roller moved to the rear).
inline double robot_rear = .3, robot_roller = .3;          // [m] behind base_link: end of the body for the plans, roller

struct Param
{
  double front = .9, rear = robot_rear, half = .35;                // body [m]
  double drum_back = robot_roller, drum_z = 1.55;                    // where the cable leaves
  double body_min = .15, body_like = .5;                   // body to the edge of the area; the area itself keeps away from things and from low flights
  double cable_never = .15;                                // [m] nearer than this: not allowed at all, rather no plan
  double cable_min = .35, cable_like = .6, cable_end = .4;  // room beside the cable: below cable_min only if there is no other way; not asked for next to its two ends
  double slack = 1.5;                                      // [m] more cable out than the straight line needs: it hangs down
  double over_z = 2.4;                                     // [m] a drone higher than this may pass over the robot that stands where it took off
  double drone_min = .9, dist_like = 1.3;                  // [m] drone to body: never nearer; to the middle of the body: liked at most
  double step = .4, turn = .4, speed = .5;                 // [m], [rad] per step at full lock (radius 1.0 m), [m/s]
  double w_reverse = 1., w_gear = 40., w_gear_low = 2., w_steer = .15, w_body = 3., w_cable = 2., w_dist = 2.5, w_sag = 1.5, w_blocked = 40., w_side = 1.5, w_behind = 6., w_lane = 5., side_slack = .6;  // [rad] free to either side
  bool straight = false;                                   // walls and beams: the robot drives on one straight line beside the flight (2026-12-31)
  // The roller is low, at the rear: the line from it to the drone should not go over the robot's own body. Angle of the drone seen from the roller,
  // 0: straight behind the robot, 90 deg: beside it, more: over the body (2026-12-31, from the branch feat/jelek-inspeksi-los).
  bool los = false;                                        // false: not looked at
  double los_like = 1.2, los_most = 1.5;                   // [rad] free up to here; the body is in the way
  double w_los = 6., w_los_out = 12.;                      // per sample: [1/rad^2] beyond los_like, [1/rad] beyond los_most
  // Rules, not costs (2026-12-31): the cable never goes round the body. [rad] no pose with the drone farther round than this, and not farther than
  // los_late when the robot is a few samples late; 9: no such rule. drum_z2: the cable is looked at from this height of the roller too, < 0: not.
  double los_hard = 9., los_late = 1.92; int los_free = 6; double drum_z2 = -1., w_goal = 1.;  // w_goal: how much the end counts
  double w_sharp = 0.;                                     // per step at full lock, with the square of the steering: a slight bend costs little, the tightest one a lot
  double lag_most = 4.5;                                  // [m] so far from the drone a path is still all right (faults)
  int min_leg = 2;                                         // steps before the gear may change again: the wheels do not start for less than 0.5 m
  double beam = 100., reach = 7.5, cell = .2; int headings = 24;
  bool ignore_cable = false;
  bool reach_check = true;                                 // false: the drone may be any distance away (reach only sizes the grid)                               // loose plan (2026-12-30): the cable is not looked at at all
};

class Planner
{
public:
  /// [rad] of the drone seen from the roller, 0: straight behind the robot. over: it is right above the roller, no angle.
  static double los_angle(const Param & p, double x, double y, double a, const Drone & d, bool * over = nullptr)
  {
    const double dx = d.x - (x - p.drum_back * std::cos(a)), dy = d.y - (y - p.drum_back * std::sin(a)); if (over) *over = std::hypot(dx, dy) < .3;
    return std::remainder(std::atan2(dy, dx) - a - M_PI, 2 * M_PI);
  }
  double los_cost(const double x, const double y, const double a, const Drone & d) const
  {
    if (!p_.los) return 0.;
    bool over = false; const double u = std::abs(los_angle(p_, x, y, a, d, &over)); if (over) return 0.;
    return p_.w_los * std::pow(std::clamp(u - p_.los_like, 0., p_.los_most - p_.los_like), 2) + (u > p_.los_most ? p_.w_los_out * (u - p_.los_most + .2) : 0.);
  }
  Planner(const Grid2 & floor, const Grid3 & space, const Param & p, const Lanes * lanes = nullptr) : f_(floor), s_(space), p_(p), lanes_(lanes) {}

  // The small area of the target (target_area.hpp, [m] to its edge, negative outside): the body stays inside it from `late` metres
  // after the inspection began; on the last `approach` metres before that it costs something to be outside. nullptr: none
  const Grid2 * keep = nullptr;
  /// {x, y, yaw}: one place for the whole inspection (a pillar the drone does not fly all the way round): the robot goes there as soon as it can and stays.
  std::vector<double> stand; double w_stand = 12;
  /// For the whole part, also while the drone is on its way there: how far the drone is counts no more.
  void stand_at(const std::vector<double> & place)
  {
    stand = place;
    if (stand.size() < 3) return;
    p_.reach_check = false; p_.w_dist = p_.w_behind = p_.w_side = 0; p_.reach = std::max(p_.reach, 9.); p_.beam = std::max(p_.beam, 250.);
    // [m] of way over the floor to it from everywhere: straight, a pillar in between holds the robot for ever
    way_.assign(size_t(f_.nx) * f_.ny, 1e9F); using Q = std::pair<float, int>; std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    const int i = std::floor((stand[0] - f_.x0) / f_.res), j = std::floor((stand[1] - f_.y0) / f_.res); if (i < 0 || j < 0 || i >= f_.nx || j >= f_.ny) { way_.clear(); return; }
    way_[size_t(j) * f_.nx + i] = 0; q.push({0.F, j * f_.nx + i});
    while (!q.empty()) {
      const auto [d, n] = q.top(); q.pop(); if (d > way_[n]) continue; const int a = n % f_.nx, b = n / f_.nx;
      for (int u = -1; u <= 1; ++u) for (int v = -1; v <= 1; ++v) {
        const int x = a + u, y = b + v; if (x < 0 || y < 0 || x >= f_.nx || y >= f_.ny) continue; const size_t o = size_t(y) * f_.nx + x; if (f_.d[o] <= 0) continue;
        const float c = d + float(f_.res * std::hypot(u, v) * (f_.d[o] < p_.half ? 4 : 1)); if (c < way_[o] - 1e-4F) { way_[o] = c; q.push({c, int(o)}); } }
    }
  }
  void beam(const double b) { p_.beam = b; }
  /// Samples at the beginning in which the drone is only on its way: far from it, or something between, counts less there. Else the robot
  /// stays in a dead end near the drone, which flies over what the robot has to go round.
  size_t travel = 0; double travel_dist = .4, travel_blocked = .25;
  /// The place counts only from sample `from` on: before it the robot follows the drone as always. From `alone` on nothing else counts (it stands, the drone flies round).
  size_t stand_from = 0, stand_alone = 0;
  /// [m] of way over the floor that may be left to the place at each sample before that: the drone flies over what the robot has to go round, near the drone it would be stuck behind it. Empty: not asked.
  std::vector<double> pace; double w_pace = 3;
  void stand_after(const std::vector<double> & place, const size_t from, const size_t alone)
  {
    const Param own = p_; stand_at(place); p_ = own; stand_from = from; stand_alone = alone;
  }
  /// Of one sample there. A step within the same sample takes back that of where it came from: counted twice, standing far away was cheaper than going.
  double stand_cost(const double x, const double y, const double a, const size_t k) const
  {
    if (stand.size() < 3) return 0.;
    if (k < stand_from) return k < pace.size() ? w_pace * std::clamp(to_stand(x, y, a) - pace[k], 0., 12.) : 0.;
    const double far = to_stand(x, y, a);
    return w_stand * (std::min(far, 1.) + .5 * std::max(0., far - 1.));
  }
  /// [m] of way to it, and near it also how far it is turned from it.
  double to_stand(const double x, const double y, const double a) const
  {
    double d = std::hypot(x - stand[0], y - stand[1]); const int i = std::floor((x - f_.x0) / f_.res), j = std::floor((y - f_.y0) / f_.res);
    if (d > .5 && !way_.empty() && i >= 0 && j >= 0 && i < f_.nx && j < f_.ny) d = std::min(way_[size_t(j) * f_.nx + i], float(d + 30.));
    return d + std::abs(std::remainder(a - stand[2], 2 * M_PI)) * std::clamp(1.5 - d / 3, 0., 1.);
  }
  /// One straight line beside the straight flight of a wall or a beam. Without it the robot came nearer between the pillars and swerved round each of them.
  struct Rail { bool on = false; double x = 0, y = 0, a = 0, lo = 0, hi = 0; size_t from = 0; } rail;
  double nose = NAN, w_nose = 40;  // [rad] along the line the nose is to point this way (away from the big thing in the middle: the drone comes nearer to it than the robot), NAN: either way
  double w_rail = 40;  // 8: near the drone was still liked better than on the line
  void find_rail(const std::vector<Drone> & D, const size_t begin)
  {
    rail = {}; if (!p_.straight || begin + 8 > D.size()) return;
    double mx = 0, my = 0, xx = 0, yy = 0, xy = 0; const double n = D.size() - begin;
    for (size_t i = begin; i < D.size(); ++i) { mx += D[i].x / n; my += D[i].y / n; }
    for (size_t i = begin; i < D.size(); ++i) { const double u = D[i].x - mx, v = D[i].y - my; xx += u * u / n; yy += v * v / n; xy += u * v / n; }
    const double a = .5 * std::atan2(2 * xy, xx - yy), c = std::cos(a), s = std::sin(a); double lo = 1e9, hi = -1e9, wide = 0;
    for (size_t i = begin; i < D.size(); ++i) { const double u = D[i].x - mx, v = D[i].y - my; lo = std::min(lo, u * c + v * s); hi = std::max(hi, u * c + v * s); wide += std::pow(v * c - u * s, 2) / n; }
    if (hi - lo < 4. || std::sqrt(wide) > .4) return;      // a pillar
    double best = 1e9; const double dl = .2;
    for (int o = -80; o <= 80; ++o) {
      const double off = o * .05; if (std::abs(off) < .8) continue;
      double run = 0, most = 0, end = 0;      // the longest piece of the line with room for the body
      for (double l = lo; l <= hi; l += dl) {
        const double x = mx + l * c - off * s, y = my + l * s + off * c; const bool out = x < f_.x0 || y < f_.y0 || x >= f_.x0 + f_.nx * f_.res || y >= f_.y0 + f_.ny * f_.res;
        const bool ok = !out && body(x, y, a) > p_.body_min + .05 && body(x, y, a + M_PI) > p_.body_min + .05 && (!keep || (inside(*keep, p_, x, y, a) > 0 && inside(*keep, p_, x, y, a + M_PI) > 0));
        run = ok ? run + dl : 0; if (run > most) { most = run; end = l; } }
      if (most < .5 * (hi - lo)) continue;
      double bad = 0, side = 0; int m = 0;
      for (size_t i = begin; i < D.size(); i += 4) {
        const double u = D[i].x - mx, v = D[i].y - my, l = std::clamp(u * c + v * s, end - most + dl, end), x = mx + l * c - off * s, y = my + l * s + off * c; ++m; if (line(x, y, D[i]) < p_.cable_min) ++bad;
        if (!std::isnan(D[i].out)) side += std::max(0., std::abs(std::remainder(std::atan2(y - D[i].y, x - D[i].x) - D[i].out, 2 * M_PI)) - p_.side_slack); }
      const double cost = std::abs(off) + 6 * bad / m + 4 * side / m + 2 * (hi - lo - most) / (hi - lo) * 4;
      if (cost < best) { best = cost; rail = {true, mx - off * s, my + off * c, a, end - most + dl, end, begin}; }
    }
    for (double l = 0; rail.on && rail.from > 0 && l < 3.; --rail.from) l += std::hypot(D[rail.from].x - D[rail.from - 1].x, D[rail.from].y - D[rail.from - 1].y);
    rail_to_ = D.size(); rail_far_ = 0;
    size_t i = begin; for (double l = 0; i > 0 && l < 6.; --i) l += std::hypot(D[i].x - D[i - 1].x, D[i].y - D[i - 1].y);
    for (; rail.on && i < D.size(); ++i) { double t = rail.a, b; rail_far_ = std::max(rail_far_, off_rail(D[i].x, D[i].y, t, b) + .5); }
  }
  /// [m] beside the line (or beyond its ends) and [rad] turned to it, either way round.
  double off_rail(const double x, const double y, double & turned_by, double & beside) const
  {
    const double c = std::cos(rail.a), s = std::sin(rail.a), l = (x - rail.x) * c + (y - rail.y) * s; beside = (y - rail.y) * c - (x - rail.x) * s;
    turned_by = std::remainder(turned_by - rail.a, M_PI); return std::hypot(beside, std::max({0., rail.lo - l, l - rail.hi}));
  }
  double rail_cost(const double x, const double y, double a, const size_t k) const
  {
    if (!rail.on || k < rail.from || k >= rail_to_) return 0.;
    const double wrong = std::isnan(nose) ? 0. : w_nose * .5 * (1. - std::cos(a - nose));
    double b; const double d = off_rail(x, y, a, b); return w_rail * (std::min(d, 1.5) + .5 * std::abs(a)) + wrong;
  }
  double late = 0, approach = 3, w_outside = 1;
  /// Where the inspection begins in the flight that is planned next.
  void inspection(const std::vector<Drone> & D, size_t begin)
  {
    if (D.empty()) return;
    find_rail(D, begin);
    const auto far = [&D](size_t a, size_t b) { return std::hypot(D[a].x - D[b].x, D[a].y - D[b].y, D[a].z - D[b].z); };
    soft_ = hard_ = std::min(begin, D.size() - 1);
    for (double l = 0; soft_ > 0 && (l += far(soft_ - 1, soft_)) < approach; ) --soft_;
    for (double l = 0; hard_ + 1 < D.size() && (l += far(hard_, hard_ + 1)) < late; ) ++hard_;
  }
  /// [m] of the body inside the small area, negative: outside.
  static double inside(const Grid2 & g, const Param & p, double x, double y, double a)
  {
    const double c = std::cos(a), s = std::sin(a), l = (p.front + p.rear) / 8, r = std::hypot(l, p.half); double m = 9;
    for (int i = 0; i < 4; ++i) { const double u = -p.rear + l * (2 * i + 1), v = x + u * c, w = y + u * s; const bool out = v < g.x0 || w < g.y0 || v >= g.x0 + g.nx * g.res || w >= g.y0 + g.ny * g.res; m = std::min(m, out ? -3. : double(g.at(v, w))); }
    return m - r;
  }

  /// Not only in the area: outside it costs `outside` per step length and sample, standing there too (else it stays there), and only the things of the map are kept away from. nullptr: never outside.
  const Grid2 * things = nullptr;
  double outside = 5.;
  int start_gear = 0;        // the gear it drives in now: starting in the other one costs `start_other`. 0: either
  double start_other = 15.;
  double body_things(double x, double y, double a) const     // room beside the body to the things of the map; not on the map: free
  {
    const Grid2 & g = *things; const double c = std::cos(a), s = std::sin(a), l = (p_.front + p_.rear) / 8, r = std::hypot(l, p_.half); double m = 9;
    for (int i = 0; i < 4; ++i) { const double u = -p_.rear + l * (2 * i + 1), v = x + u * c, w = y + u * s; if (v < g.x0 || w < g.y0 || v >= g.x0 + g.nx * g.res || w >= g.y0 + g.ny * g.res) continue; m = std::min(m, double(g.at(v, w))); }
    return m - r;
  }
  const std::atomic<bool> * stop = nullptr;      // true: no longer needed, plan() throws
  double deadline = 0.0;                         // [s, steady clock] > 0: past it, search() throws "time limit" (2026-12-30)
  static double steady_now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  double body_min() const { return p_.body_min; }
  void body_min(double m) { p_.body_min = m; }
  double body(double x, double y, double a) const          // room beside the body: four circles
  {
    const double c = std::cos(a), s = std::sin(a), l = (p_.front + p_.rear) / 8, r = std::hypot(l, p_.half); double m = 9;
    for (int i = 0; i < 4; ++i) { const double u = -p_.rear + l * (2 * i + 1); m = std::min(m, double(f_.at(x + u * c, y + u * s))); }
    return m - r;
  }
  double line(double x, double y, const Drone & d) const   // room beside the cable, drum at (x, y)
  {
    const double a = line_from(x, y, d, p_.drum_z);
    return p_.drum_z2 > 0 && a > 0 ? std::min(a, line_from(x, y, d, p_.drum_z2)) : a;
  }
  double line_from(double x, double y, const Drone & d, const double top) const
  {
    const double dx = d.x - x, dy = d.y - y, dz = d.z - top, L = std::sqrt(dx * dx + dy * dy + dz * dz); double m = 9;
    for (double t = p_.cable_end; t < L - p_.cable_end; ) { const double u = t / L; const double r = s_.at(x + u * dx, y + u * dy, top + u * dz); m = std::min(m, r); t += std::max(.08, .8 * (r - p_.cable_like)); }
    return m;
  }
  /// How much of the hanging cable can touch something, 0..1. With e more metres than the chord L a cable hangs about
  /// sqrt(3/8 L e) below it; the automatic drum keeps it somewhere between that and straight, so all of it is looked at.
  double sag(double x, double y, const Drone & d) const
  {
    const double dx = d.x - x, dy = d.y - y, dz = d.z - p_.drum_z, L = std::sqrt(dx * dx + dy * dy + dz * dz), S = std::sqrt(.375 * L * p_.slack); int n = 0, hit = 0;
    for (double t = p_.cable_end; t < L - p_.cable_end; t += .15) { const double u = t / L, low = 4 * S * u * (1 - u); ++n;
      for (double h = .15; h <= low + .01; h += .15) { const double z = p_.drum_z + u * dz - h; if (z < .6) break; if (s_.at(x + u * dx, y + u * dy, z) < .12) { ++hit; break; } } }
    return n ? double(hit) / n : 0.;
  }
  double sag(double x, double y, double a, const Drone & d) const { return sag(x - p_.drum_back * std::cos(a), y - p_.drum_back * std::sin(a), d); }
  double cable(double x, double y, double a, const Drone & d) const { return line(x - p_.drum_back * std::cos(a), y - p_.drum_back * std::sin(a), d); }

  /// start: any pose if empty, else {x, y, yaw}; goal: where it should end, as near as it gets, empty: anywhere; {x, y, yaw, 1}: with this heading, not the other way round
  /// Turning round costs a lot, reversing nothing. Only when that gives no path, or one that lags or ends elsewhere, gears are cheap.
  std::vector<Step> plan(const std::vector<Drone> & D, const std::vector<double> & start = {}, const std::vector<double> & goal = {})
  {
    std::vector<Step> a; double bad = 1e9; std::string why; below_ = 0;
    try { a = plan_gears(D, start, goal); bad = faults(a, D, goal); if (bad <= 0) return a; } catch (const std::runtime_error & e) { why = e.what(); }
    // Following behind after the take-off is only liked. No good way so (often a dead end far ahead): search wider, then like it less, at last not at all.
    const double w = p_.w_behind, beam = p_.beam;
    for (const auto & [like, wide] : {std::pair{1., 2.}, {.5, 1.}, {.5, 2.}, {.25, 1.}, {0., 1.}}) {
      if (!below_ || bad <= 1. || w <= 0 || (stop && *stop)) break;
      p_.w_behind = like * w; p_.beam = wide * beam;
      try { auto b = plan_gears(D, start, goal); if (const double c = faults(b, D, goal); a.empty() || c < bad - .05) { a = std::move(b); bad = c; } } catch (const std::runtime_error &) {}
    }
    p_.w_behind = w; p_.beam = beam;
    if (a.empty()) throw std::runtime_error(why);
    return a;
  }
  std::vector<Step> plan_gears(const std::vector<Drone> & D, const std::vector<double> & start, const std::vector<double> & goal)
  {
    const double w = p_.w_gear; std::vector<Step> a; double bad = 1e9;
    try { a = search(D, start, goal); bad = faults(a, D, goal); if (bad <= 0) return a; } catch (const std::runtime_error &) { if (w <= p_.w_gear_low) throw; }
    if (w <= p_.w_gear_low) return a;  // no cheap gears allowed (w_gear_low >= w_gear): the first one, faults or not
    p_.w_gear = std::min(w, p_.w_gear_low); std::vector<Step> b;
    try { b = search(D, start, goal); } catch (const std::runtime_error &) { p_.w_gear = w; if (a.empty()) throw; return a; }
    p_.w_gear = w; return a.empty() || faults(b, D, goal) < bad - .05 ? b : a;
  }
  /// [m] by which it ends beside the goal or lags behind the drone, beyond what is all right.
  double faults(const std::vector<Step> & r, const std::vector<Drone> & D, const std::vector<double> & goal) const
  {
    if (r.empty()) return 1e9;
    const double at_first = std::hypot(D[std::max(r[0].k, 0)].x - r[0].x, D[std::max(r[0].k, 0)].y - r[0].y) + .3;  // as far as it is already when it begins (the drone beyond the big thing in the middle) is no fault of the path
    double lag = 0, miss = 0; for (const auto & e : r) { const auto & d = D[std::max(e.k, 0)]; lag = std::max(lag, std::hypot(d.x - e.x, d.y - e.y)); }
    if (goal.size() >= 3) {
      const auto & e = r.back(); const auto off = [&](const std::vector<double> & g) { return std::hypot(e.x - g[0], e.y - g[1]) + std::max(0., std::abs(std::remainder(e.yaw - g[2], 2 * M_PI)) - (goal.size() > 3 ? .3 : .6)); };
      miss = goal.size() > 3 ? off(goal) : std::min(off(goal), off(turned(goal))); }
    return std::max(0., miss - .4) + (stand.empty() ? std::max(0., lag - std::max({p_.lag_most, rail_far_, at_first})) : 0.);
  }
  std::vector<Step> search(const std::vector<Drone> & D, const std::vector<double> & start, const std::vector<double> & goal)
  {
    double x1 = -1e9, y1 = -1e9; x0_ = y0_ = 1e9;
    if (rail.on && start.size() == 3) { double a = start[2], b; if (off_rail(start[0], start[1], a, b) < 1.5) rail.from = 0; }      // it stands there already: it does not go to meet the drone
    for (const auto & d : D) { x0_ = std::min(x0_, d.x); y0_ = std::min(y0_, d.y); x1 = std::max(x1, d.x); y1 = std::max(y1, d.y); }
    x0_ -= p_.reach; y0_ -= p_.reach; nx_ = (x1 + p_.reach - x0_) / p_.cell + 1; ny_ = (y1 + p_.reach - y0_) / p_.cell + 1;
    const size_t N = size_t(nx_) * ny_ * p_.headings * 2; pool_.clear(); std::vector<Cell> now, next; std::vector<int> slot(N, -1), used; line_[0].assign(size_t(nx_) * ny_, -1.F); line_[1] = line_[0]; sag_[0] = sag_[1] = line_[0];
    const auto put = [&](const Node & n, double c, std::vector<Cell> & to) {       // keeps the cheapest in every cell
      const long i = index(n); if (i < 0) return false;
      if (slot[i] >= 0) { if (to[slot[i]].c <= c + 1e-4) return false; }
      else { slot[i] = to.size(); used.push_back(i); to.push_back({}); }
      pool_.push_back(n); to[slot[i]] = {float(c), int(pool_.size() - 1)}; return true;
    };
    const auto wipe = [&] { for (int i : used) slot[i] = -1; used.clear(); };
    if (start.size() == 3) for (int g : {1, -1}) put({float(start[0]), float(start[1]), float(start[2]), -1, 0, int8_t(g)}, start_gear && g != start_gear ? start_other : 0., now);
    else for (int i = 0; i < nx_; ++i) for (int j = 0; j < ny_; ++j) for (int h = 0; h < p_.headings; ++h) {
      Node n{float(x0_ + (i + .5) * p_.cell), float(y0_ + (j + .5) * p_.cell), float((h + .5) * 2 * M_PI / p_.headings - M_PI), -1, 0, 1}; double c = 0;
      const double r = body(n.x, n.y, n.a); if (keep && hard_ == 0 && inside(*keep, p_, n.x, n.y, n.a) < 0) continue; if (r < p_.body_min + .05 || !near(n, D[0], c, p_.drone_min)) continue; const double l = look(n, D, 0, 0);
      if (p_.cable_never > -1e8 && l < .25) continue;  // 2026-12-30: no cable rule when cable_never is off
      c += 4 * (p_.w_cable * std::max(0., p_.cable_like - l) + p_.w_body * std::max(0., p_.body_like - r)); for (int g : {1, -1}) { n.g = g; put(n, c, now); } }
    if (now.empty()) throw std::runtime_error("no place to stand at the beginning");
    const double out_most = start.size() == 3 ? std::min(-.05, body(start[0], start[1], start[2]) - .01) : 0.;
    wipe(); double begin = p_.cable_never, beside = p_.drone_min;      // where it stands already the cable or the drone may be nearer than that: then it may leave, for the first samples
    if (start.size() == 3) { const Node & n = pool_[now[0].n]; for (size_t i = 0; i < std::min<size_t>(D.size(), 6); ++i) if (!D[i].over) beside = std::min(beside, gap(n, D[i]) - .02); begin = std::max(.03, std::min(begin, std::min(look(n, D, 0, 0), D.size() > 1 ? look(n, D, 1, 1) : 9.) - .02)); line_[1].assign(line_[1].size(), -1.F); }
    if (p_.ignore_cable || p_.cable_never < -1e8) begin = -1e9;  // 2026-12-30: cable_never off
    los_first_ = 0; if (start.size() == 3) for (size_t i = 0; i < std::min<size_t>(D.size(), 2); ++i) los_first_ = std::max(los_first_, std::abs(los_angle(p_, start[0], start[1], start[2], D[i])));
    // It took off from the robot and flies away over it: the robot may stand still below until it has passed, instead of driving out of its way.
    size_t below = 0;
    if (start.size() == 3) for (const Node & n = pool_[0]; below < D.size() && D[below].z > p_.over_z && gap(n, D[below]) < (p_.drone_min > 0 ? p_.drone_min : .9); ) ++below;  // the take off over the robot, also with drone_min off
    below_ = below;
    // ... and then it follows behind, along the line the drone has flown, for the first metres: beside it is as good for the cable, but a swerve for nothing.
    const auto behind = [&](const Node & n, size_t k) {
      if (!below || k >= std::min(hard_, below + 30)) return 0.;      // about 7.5 m
      const double l = (p_.front - p_.rear) / 2, x = n.x + l * std::cos(n.a), y = n.y + l * std::sin(n.a); double m = 1.5;
      for (size_t i = k > 16 ? k - 16 : 0; i <= k; ++i) m = std::min(m, std::hypot(D[i].x - x, D[i].y - y));
      return p_.w_behind * std::max(0., m - .1); };
    const auto sight = [&](const Node & n, size_t k) { return stand.size() >= 3 && k >= stand_from ? 0. : los_cost(n.x, n.y, n.a, D[k + 1]); };   // where it stands at a pillar the place is chosen already
    const auto steer = [&](const double w) { return p_.w_steer * std::abs(w) + p_.w_sharp * std::pow(w / p_.turn, 2); };
    const auto waits = [&](const Node & n, size_t k) { return k <= below && below > 0 && std::hypot(n.x - start[0], n.y - start[1]) < 1e-3; };
    for (size_t k = 0; k + 1 < D.size(); ++k) {
      if (stop && *stop) throw std::runtime_error("not needed");
      if (deadline > 0.0 && steady_now() > deadline) throw std::runtime_error("time limit");
      const double ds = std::sqrt(std::pow(D[k + 1].x - D[k].x, 2) + std::pow(D[k + 1].y - D[k].y, 2) + std::pow(D[k + 1].z - D[k].z, 2));
      const int steps = std::max(1, int(p_.speed * ds / D[k].v / p_.step + .3)); next.clear(); if (k) { std::swap(line_[0], line_[1]); std::swap(sag_[0], sag_[1]); } else line_[0].assign(line_[0].size(), -1.F); line_[1].assign(line_[1].size(), -1.F); sag_[1].assign(sag_[1].size(), -1.F);
      float best = 1e9; for (const auto & c : now) best = std::min(best, c.c);
      const auto place = [&](Node n, double c) {       // cost of being there while the drone goes from k to k + 1
        double e = 0; const bool alone = stand_alone && k >= stand_alone; const double least = waits(n, k) ? -1. : k < 5 ? beside : p_.drone_min; if (!near(n, D[k], e, least) || !near(n, D[k + 1], e, least)) return false;
        if (p_.los_hard < 8. && !clear_of_body(n, D, k)) return false;
        if (alone) e = 0;
        if (k < travel) e *= travel_dist;
        e += stand_cost(n.x, n.y, n.a, k) + rail_cost(n.x, n.y, n.a, k) + sight(n, k);
        if (keep && k + 1 >= soft_) { const double o = inside(*keep, p_, n.x, n.y, n.a); if (o < 0) { if (k + 1 >= hard_) return false; e += w_outside * std::min(-o, 3.); } }
        const double r = p_.ignore_cable || alone ? 9. : std::min(look(n, D, k, 0), look(n, D, k + 1, 1)); if (r < (k < 5 ? begin : p_.cable_never)) return false; c += e + behind(n, k) + (r < p_.cable_min ? p_.w_blocked * (k < travel ? travel_blocked : 1.) : p_.w_cable * std::max(0., p_.cable_like - r)) + (p_.ignore_cable || alone ? 0. : p_.w_sag * hang(n, D, k + 1)); if (things && body(n.x, n.y, n.a) < p_.body_min) c += outside * p_.step; n.k = k + 1; return put(n, c, next); };
      for (const auto & c : now) { if (c.c > best + p_.beam) continue; Node n = pool_[c.n]; n.from = c.n; place(n, c.c); }
      size_t a = 0;
      for (int s = 0; s < steps; ++s) {
        float low = 1e9; for (const auto & c : next) low = std::min(low, c.c);        // cheapest so far, with what this sample itself costs
        const size_t b = next.size(); std::vector<Cell> F(next.begin() + (s ? a : 0), next.begin() + b); a = b;
        for (const auto & c : F) {
          if (c.c > low + p_.beam) continue;
          const Node n = pool_[c.n];
          const double was = rail_cost(n.x, n.y, n.a, k) + sight(n, k);
          for (int g : {1, -1}) for (int t = -2; t <= 3; ++t) {
            if (g != n.g && n.run < p_.min_leg) continue;
            double w = t * p_.turn / 2;
            if (t == 3) {      // onto the line and along it, not in the five coarse steers: those never lie quite along it
              if (!rail.on || k < rail.from || k >= rail_to_) continue;
              double e = n.a, b; if (off_rail(n.x, n.y, e, b) > .6 || std::abs(e) > .6) continue;
              if (std::cos(n.a - rail.a) < 0) b = -b;       // beside it, seen in the way it looks
              w = std::clamp(-e - g * std::clamp(.8 * b, -.35, .35), -p_.turn, p_.turn); }
            const double m = n.a + w / 2; Node q{float(n.x + g * p_.step * std::cos(m)), float(n.y + g * p_.step * std::sin(m)), float(std::remainder(n.a + w, 2 * M_PI)), c.n, 0, int8_t(g), int8_t(g == n.g ? std::min(n.run + 1, 9) : 1)};
            const double plain = p_.step * (g > 0 ? 1. : p_.w_reverse) + (g != n.g ? p_.w_gear : 0.) + steer(w);      // it costs at least this
            { const long i = index(q); if (i < 0 || (slot[i] >= 0 && next[slot[i]].c <= c.c + plain - (stand.size() >= 3 && k >= stand_from ? 1.5 * w_stand * p_.step * 2 : 0.) - was)) continue; }      // there is a cheaper one already
            const double r = std::min(body(q.x, q.y, q.a), body((n.x + q.x) / 2, (n.y + q.y) / 2, m));
            if (r < p_.body_min && r < body(n.x, n.y, n.a) + .02) {      // too near the edge: only away from it
              // the area is a must: from inside never out (5 cm: a robot at its very edge has to be able to leave it); from outside only not farther out
              if (!things || r < out_most || (r < -.05 && body(n.x, n.y, n.a) >= 0)) continue;
              const double b = std::min(body_things(q.x, q.y, q.a), body_things((n.x + q.x) / 2, (n.y + q.y) / 2, m)); if (b < .05 && b < body_things(n.x, n.y, n.a) + .02) continue;
            }
            place(q, c.c - stand_cost(n.x, n.y, n.a, k) - was + p_.step * ((g > 0 ? 1. : p_.w_reverse) + p_.w_body * std::max(0., p_.body_like - r) + (lanes_ ? p_.w_lane * lanes_->off(q.x, q.y, q.a) : 0.)) + (g != n.g ? p_.w_gear : 0.) + steer(w));
          }
        }
      }
      wipe(); std::swap(now, next); if (now.empty()) throw std::runtime_error("no way on at sample " + std::to_string(k));
    }
    if (goal.size() >= 3) for (auto & c : now) {      // the body on the same place, looking either way: it can drive both ways; not with a 4th value
      const Node & n = pool_[c.n]; const auto far = [&](const std::vector<double> & g) { return p_.w_goal * (20 * (std::pow(n.x - g[0], 2) + std::pow(n.y - g[1], 2)) + 60 * (1 - std::cos(n.a - g[2]))); };
      c.c += goal.size() > 3 ? far(goal) + 400 * (1 - std::cos(n.a - goal[2])) : std::min(far(goal), far(turned(goal))); }
    const auto e = std::min_element(now.begin(), now.end(), [](const Cell & a, const Cell & b) { return a.c < b.c; }); cost = e->c; nodes = pool_.size();
    std::vector<Step> r; for (int i = e->n; i >= 0; i = pool_[i].from) r.push_back({pool_[i].x, pool_[i].y, pool_[i].a, pool_[i].k, pool_[i].g});
    std::reverse(r.begin(), r.end()); return r;
  }
  /// The same place of the body, looking the other way.
  std::vector<double> turned(const std::vector<double> & q) const { const double l = p_.front - p_.rear; return {q[0] + l * std::cos(q[2]), q[1] + l * std::sin(q[2]), std::remainder(q[2] + M_PI, 2 * M_PI)}; }
  double cost = 0; size_t nodes = 0;

private:
  double los_first_ = 0;      // where it stands at the beginning: it may leave from there
  struct Node { float x, y, a; int from, k; int8_t g; int8_t run = 9; };      // run: steps in this gear
  struct Cell { float c; int n; };
  long index(const Node & n) const
  {
    const int i = std::floor((n.x - x0_) / p_.cell), j = std::floor((n.y - y0_) / p_.cell), h = int(std::floor((n.a + M_PI) / (2 * M_PI) * p_.headings)) % p_.headings;
    return i < 0 || j < 0 || i >= nx_ || j >= ny_ ? -1 : ((long(j) * nx_ + i) * p_.headings + std::max(h, 0)) * 2 + (n.g > 0);
  }
  bool clear_of_body(const Node & n, const std::vector<Drone> & D, const size_t k) const
  {
    for (const size_t q : {k, k + 1}) {
      bool over = false; const double u = std::abs(los_angle(p_, n.x, n.y, n.a, D[q], &over));
      if (!over && u > (k < static_cast<size_t>(p_.los_free) ? std::max(p_.los_hard, los_first_ + .05) : p_.los_hard)) return false;
    }
    if (k >= static_cast<size_t>(p_.los_free)) for (const size_t q : {k + 3, k + 5}) if (q < D.size()) {
      if (std::hypot(D[q].x - n.x + p_.drum_back * std::cos(n.a), D[q].y - n.y + p_.drum_back * std::sin(n.a)) < .5 || std::abs(los_angle(p_, n.x, n.y, n.a, D[q])) > p_.los_late) return false;
    }
    return true;
  }
  double look(const Node & n, const std::vector<Drone> & D, size_t k, int side)     // one ray per cell of the drum
  {
    const int i = std::floor((n.x - p_.drum_back * std::cos(n.a) - x0_) / p_.cell), j = std::floor((n.y - p_.drum_back * std::sin(n.a) - y0_) / p_.cell); if (i < 0 || j < 0 || i >= nx_ || j >= ny_) return 0;
    float & v = line_[side][size_t(j) * nx_ + i]; if (v < 0) v = line(x0_ + (i + .5) * p_.cell, y0_ + (j + .5) * p_.cell, D[k]); return v;
  }
  double hang(const Node & n, const std::vector<Drone> & D, size_t k)      // after look(n, D, k, 1)
  {
    const int i = std::floor((n.x - p_.drum_back * std::cos(n.a) - x0_) / p_.cell), j = std::floor((n.y - p_.drum_back * std::sin(n.a) - y0_) / p_.cell); if (i < 0 || j < 0 || i >= nx_ || j >= ny_) return 1;
    float & v = sag_[1][size_t(j) * nx_ + i]; if (v < -.5F) v = sag(x0_ + (i + .5) * p_.cell, y0_ + (j + .5) * p_.cell, D[k]); return v;
  }
  double gap(const Node & n, const Drone & d) const      // drone to body, seen from above
  {
    const double dx = d.x - n.x, dy = d.y - n.y, u = dx * std::cos(n.a) + dy * std::sin(n.a), v = -dx * std::sin(n.a) + dy * std::cos(n.a);
    return std::hypot(std::max({u - p_.front, -p_.rear - u, 0.}), std::max(std::abs(v) - p_.half, 0.));
  }
  bool near(const Node & n, const Drone & d, double & c, double least) const
  {
    const double dx = d.x - n.x, dy = d.y - n.y, u = dx * std::cos(n.a) + dy * std::sin(n.a), v = -dx * std::sin(n.a) + dy * std::cos(n.a);
    const double b = std::hypot(std::max({u - p_.front, -p_.rear - u, 0.}), std::max(std::abs(v) - p_.half, 0.)); if (b < least && !d.over) return false;
    const double h = std::hypot(dx, dy); if (p_.reach_check && h > p_.reach) return false;
    if (!std::isnan(d.out)) c += p_.w_side * std::pow(std::max(0., std::abs(std::remainder(std::atan2(-dy, -dx) - d.out, 2 * M_PI)) - p_.side_slack), 2) / 2;
    c += p_.w_dist * std::pow(std::max(0., std::hypot(u - (p_.front - p_.rear) / 2, v) - p_.dist_like), 2) / 2; return true;
  }
  const Grid2 & f_; const Grid3 & s_; Param p_; const Lanes * lanes_; double x0_{}, y0_{}; int nx_{}, ny_{}; std::vector<Node> pool_; std::vector<float> way_; std::vector<float> line_[2], sag_[2]; size_t soft_ = 0, hard_ = 0, below_ = 0, rail_to_ = 0; double rail_far_ = 0;  // [m] the drone goes on where the line ends (no room for the robot): that far is no fault
};
}  // namespace cable
