// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0

#include "autoware/follow_manager/follow_core.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <limits>
#include <memory>
#include <random>
#include <vector>

using namespace autoware::follow_manager;  // NOLINT
constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

LanePath lane()
{
  std::vector<Point> l, r;
  const double c = std::sqrt(0.5);
  for (int i = 0; i <= 20; ++i) {
    l.push_back({i * c - 1.0 * c, i * c + 1.0 * c, 0});
    r.push_back({i * c + 3.0 * c, i * c - 3.0 * c, 0});
  }
  return LanePath(l, r, -0.5);
}

struct In
{
  bool drone{true}, odom{true}, watchdog{true}, answer{true}, automatic{true};
};

/// Ideal robot on the path, obeys the limit and drives toward the goal of the accepted route.
struct World
{
  explicit World(double link_x = -0.6, double link_at = 2.5) : link(link_x), drone(link_at)
  {
    s = link_at - link_x + 2.0;  // positions in the tests start 2 m inside the lanelet
    fresh();
    core->set_route_state(2);
    core->set_enabled(true, t);
  }
  void fresh()  // a new process: no memory
  {
    core = std::make_unique<FollowCore>(Params{});
    core->set_lanes({{7, path}}, "no map");
    core->set_link(link, 0.0);
    pending.reset();
  }
  std::optional<double> step(const In & in = {}, const Point * raw = nullptr)
  {
    t += 0.1;
    const auto e = path.at(s);
    if (in.odom) {
      core->set_odometry(
        t, e.position.x - side * std::sin(e.yaw), e.position.y + side * std::cos(e.yaw), e.yaw, v);
    }
    if (raw) {
      core->set_drone(t, raw->x, raw->y);
    } else if (in.drone) {
      const auto d = path.at(drone + 2.0).position;
      core->set_drone(t, d.x, d.y);
    }
    core->set_auto_mode(in.automatic);
    if (in.watchdog) core->set_watchdog(t);
    if (pending && in.answer) {
      const auto r = *pending;
      pending.reset();
      core->set_route_state(4);
      dir = r.direction;
      goal = r.goal_s;
      core->set_route(true, true);
      core->set_route_result(r.generation, true, t);
    }
    const auto out = core->step(t);
    if (out.route) {
      EXPECT_LT(std::abs(v), 0.021) << "new route while moving";
      pending = out.route;
      ++routes;
    }
    double want = 0.0;
    if (goal && dir * (*goal - s) > 0.05) want = dir * out.velocity_limit.value_or(0.0);
    const double up = dir * (want - v);
    v += dir * std::clamp(up, -0.1, 0.06);
    s += 0.1 * v;
    return out.velocity_limit;
  }
  void run(double sec, const In & in = {})
  {
    for (int i = 0; i < sec * 10; ++i) step(in);
  }
  void fly(double to, double speed = 0.3)
  {
    while (std::abs(to - drone) > 1e-6) {
      drone += std::clamp(to - drone, -speed * 0.1, speed * 0.1);
      step();
    }
  }
  double at() const { return s + link - 2.0; }
  LanePath path{lane()};
  std::unique_ptr<FollowCore> core;
  double link, drone, s{0}, v{0}, t{100}, side{0};  // side: robot beside the path, left positive
  int dir{1}, routes{0};
  std::optional<double> goal;
  std::optional<RouteRequest> pending;
};

TEST(Follow, PassesForAnyLink)
{
  for (const double link : {0.0, -0.3, -0.6, -1.2, 0.4}) {
    World w(link);
    w.run(2);
    EXPECT_EQ(w.routes, 0) << "moved before the drone did";
    for (const double to : {10.0, 2.5, 10.0, 2.5, 10.0}) {
      w.fly(to);
      w.run(8);
      EXPECT_NEAR(w.at(), to, 0.2) << link;
    }
    EXPECT_EQ(w.routes, 5);
  }
}
TEST(Follow, HoverInTheMiddleStopsAndContinues)
{
  World w;
  w.fly(6.0);
  w.run(8);
  EXPECT_NEAR(w.at(), 6.0, 0.2);
  EXPECT_EQ(w.v, 0.0);
  const double s = w.s;
  w.run(120);  // a long hover
  EXPECT_EQ(w.s, s);
  w.fly(9.0);
  w.run(8);
  EXPECT_NEAR(w.at(), 9.0, 0.2);
  EXPECT_EQ(w.routes, 1);
}
TEST(Follow, HoverDriftDoesNotMoveTheRobot)
{
  World w;
  w.fly(6.0);
  w.run(8);
  const double s = w.s;
  for (int i = 0; i < 600; ++i) {
    w.drone = 6.0 + 0.2 * std::sin(0.13 * i);
    w.step();
  }
  EXPECT_NEAR(w.s, s, 0.01);
}
TEST(Follow, TurnsBackInTheMiddle)
{
  World w;
  w.fly(6.0);
  w.fly(3.0);
  w.run(8);
  EXPECT_NEAR(w.at(), 3.0, 0.2);
  EXPECT_EQ(w.routes, 2);
}
TEST(Follow, HoldsWithoutLink)
{
  World w;
  w.core = std::make_unique<FollowCore>(Params{});
  w.core->set_lanes({{7, w.path}}, "no map");
  w.core->set_route_state(2);
  w.core->set_enabled(true, w.t);
  w.drone = 8.0;
  w.run(5);
  EXPECT_EQ(w.step(), 0.0);
  EXPECT_EQ(w.routes, 0);
}
TEST(Follow, MissingInputsStopAndRecover)
{
  for (int k = 0; k < 4; ++k) {
    World w;
    w.fly(6.0);
    In in;
    (k == 0 ? in.drone : k == 1 ? in.odom : k == 2 ? in.watchdog : in.automatic) = false;
    w.run(1.3, in);
    for (int i = 0; i < 30; ++i) EXPECT_EQ(w.step(in), 0.0) << k;
    w.run(3);
    w.fly(9.0);
    w.run(8);
    EXPECT_NEAR(w.at(), 9.0, 0.2) << k;
  }
}
TEST(Follow, BadValuesAreRejected)
{
  World w;
  w.fly(6.0);
  for (const Point p : {Point{NaN, 1, 0}, Point{1e308 * 10, 0, 0}, Point{500, -3, 0}}) {
    w.step({}, &p);
    EXPECT_NEAR(*w.core->drone_s(), 8.0, 0.2);
  }
  EXPECT_FALSE(w.core->set_odometry(w.t, NaN, 0, 0, 0));
}
TEST(Follow, OdometryGapIsNotStandstill)
{
  World w;
  w.fly(6.0);
  const double v = w.v;
  ASSERT_GT(v, 0.1);
  w.core->set_route(false, false);  // -> STOPPING, while the odometry pauses
  w.drone = 9.0;
  In in;
  in.odom = false;
  for (int i = 0; i < 4; ++i) {
    w.v = v;  // it does not slow down
    w.step(in);
  }
  w.v = v;
  w.step();
  EXPECT_EQ(w.core->state(), State::STOPPING);
}
TEST(Follow, NoAnswerAndLateAnswer)
{
  World w;
  w.run(1);
  w.drone = 5.0;
  In in;
  in.answer = false;
  w.run(2.0, in);  // 0.5 s until the jump is believed, then start_time
  ASSERT_TRUE(w.pending);
  const auto old = w.pending->generation;
  w.run(3.2, in);
  const auto state = w.core->state();
  w.core->set_route_result(old, true, w.t);
  EXPECT_EQ(w.core->state(), state);
  w.run(20, in);
  EXPECT_EQ(w.step(in), 0.0);
  w.run(20);
  EXPECT_NEAR(w.at(), 5.0, 0.2);
}
TEST(Follow, ForeignRouteStops)
{
  World w;
  w.fly(6.0);
  w.core->set_route(false, false);
  EXPECT_EQ(w.step(), 0.0);
  w.run(5);
  w.fly(9.0);
  w.run(8);
  EXPECT_NEAR(w.at(), 9.0, 0.2);
}
TEST(Follow, RestartAnywhere)
{
  for (const double at : {3.2, 6.0, 9.0}) {
    World w;
    w.fly(at);
    w.fresh();
    w.core->set_route_state(4);
    w.core->set_route(true, false);
    EXPECT_FALSE(w.step());  // does not know yet whether it is enabled
    w.core->set_enabled(true, w.t);
    w.fly(9.5);
    w.run(10);
    EXPECT_NEAR(w.at(), 9.5, Params{}.start_gap);  // standing: starts only beyond start_gap
  }
}
TEST(Follow, DisabledHoldsUntilNextRoute)
{
  World w;
  w.fly(6.0);
  w.core->set_enabled(false, w.t);
  w.run(3);
  EXPECT_EQ(w.step(), 0.0);
  w.core->set_route(false, false);
  EXPECT_FALSE(w.step());
}
TEST(Follow, StaysInsideTheLanelet)
{
  World w;
  w.fly(18.0);
  w.run(8);
  EXPECT_LT(w.s, w.path.length() - 3.3);  // never "arrived" at the goal, 1.3 m from the end
  w.fly(-3.0);
  w.run(8);
  EXPECT_GT(w.s, 3.3);
}
TEST(Follow, BadParametersAndLanes)
{
  Params p;
  p.goal_margin = 5.0;
  EXPECT_THROW(FollowCore{p}, std::invalid_argument);
  p = Params{};
  p.end_margin = 3.0;  // would stand within the arrival distance of the goal
  EXPECT_THROW(FollowCore{p}, std::invalid_argument);
  p = Params{};
  p.v_max = NaN;
  EXPECT_THROW(FollowCore{p}, std::invalid_argument);
  EXPECT_THROW(LanePath({}, {}, 0.0), std::invalid_argument);
  EXPECT_THROW(LanePath({{0, 0, 0}, {0, 0, 0}}, {{1, 0, 0}, {1, 0, 0}}, 0.0), std::invalid_argument);
}
TEST(Follow, RandomAbuse)
{
  for (unsigned seed = 0; seed < 3000; ++seed) {
    std::mt19937 g(seed);
    const auto u = [&](double a, double b) { return std::uniform_real_distribution<>(a, b)(g); };
    World w(-0.6, u(2.0, 10.0));
    In in;
    for (int i = 0; i < 400; ++i) {
      if (u(0, 1) < .03) in = In{u(0, 1) > .3, u(0, 1) > .3, u(0, 1) > .3, u(0, 1) > .3};
      if (u(0, 1) < .02) w.core->set_route_state(static_cast<int>(u(0, 9)));
      if (u(0, 1) < .01) w.core->set_route(u(0, 1) < .5, false);
      if (u(0, 1) < .01) w.core->set_enabled(u(0, 1) < .7, w.t);
      if (u(0, 1) < .01) {
        w.fresh();
        w.core->set_enabled(true, w.t);
        w.core->set_route_state(4);
      }
      if (u(0, 1) < .02) w.t += u(0, 3);
      w.drone = std::clamp(w.drone + u(-.06, .06), 1.0, 12.0);
      const Point bad{u(0, 1) < .3 ? NaN : u(-99, 99), u(-99, 99), 0};
      const auto limit = w.step(in, in.drone && u(0, 1) < .1 ? &bad : nullptr);
      if (*w.core->enabled()) {
        ASSERT_TRUE(limit && std::isfinite(*limit) && *limit >= 0 && *limit <= Params{}.v_max + 1e-9) << seed;
        const bool drives = w.core->reason().empty() && w.core->state() == State::MOVE;
        ASSERT_TRUE(drives || *limit == 0.0) << seed;
      }
    }
    w.core->set_enabled(true, w.t);
    w.core->set_route_state(4);
    w.drone = 6.0;
    w.run(45);
    ASSERT_NEAR(w.at(), 6.0, Params{}.start_gap) << seed << " " << w.core->reason();
  }
}

TEST(FollowCore, HeldOnlyFarOutsideTheLanelet)
{
  // the lanelet reaches 1 m left and 3 m right of the path
  for (const double side : {1.9, 0.0, -1.9, -2.8, -3.9}) {
    World w;
    w.side = side;
    w.fly(6.0);
    w.run(5.0);
    EXPECT_NEAR(w.at(), 6.0, 0.6) << side << " " << w.core->reason();
  }
  for (const double side : {2.1, 3.0, -4.1, -5.0}) {
    World w;
    w.fly(4.0);
    w.side = side;  // pushed out while it drives
    w.step();
    EXPECT_EQ(w.step().value_or(-1.0), 0.0) << side;
    EXPECT_EQ(w.core->reason(), "robot not on the inspection lanelet");
    w.side = 0.0;  // back inside: it goes on by itself
    w.fly(6.0);
    w.run(5.0);
    EXPECT_NEAR(w.at(), 6.0, 0.6) << side << " " << w.core->reason();
  }
}

/// Reported position = truth + white noise + slow drift, as from a drone that localizes itself.
struct Noise
{
  Noise(unsigned seed, double white_m, double drift_m) : g(seed), white(white_m), drift(drift_m) {}
  double next()
  {
    const double keep = std::exp(-0.1 / 3.0);
    x = keep * x + drift * std::sqrt(1.0 - keep * keep) * n(g);
    return x + white * n(g);
  }
  std::mt19937 g;
  std::normal_distribution<double> n;
  double white, drift, x{0};
};

TEST(FollowCore, NoiseDoesNotTurnTheRobotAround)
{
  for (unsigned seed = 0; seed < 20; ++seed) {
    World w;
    Noise noise(seed, 0.05, 0.12);
    double at = 2.5;
    const auto step = [&] { w.drone = at + noise.next(); w.step(); };
    const auto fly = [&](const double to) {
      while (std::abs(to - at) > 1e-6) {
        at += std::clamp(to - at, -0.03, 0.03);
        step();
      }
    };
    fly(7.0);
    for (int i = 0; i < 3000; ++i) step();  // hover for 5 minutes
    EXPECT_EQ(w.routes, 1) << seed;
    EXPECT_NEAR(w.at(), 7.0, 0.6) << seed;
    fly(3.0);  // a real turn is still followed
    for (int i = 0; i < 100; ++i) step();
    EXPECT_EQ(w.routes, 2) << seed;
    EXPECT_NEAR(w.at(), 3.0, 0.6) << seed;
  }
}
TEST(FollowCore, ShortExcursionIsNoTurn)
{
  World w;
  w.fly(7.0);
  w.run(8);
  w.drone = 5.8;  // 1.2 m back, but only for 0.7 s
  w.run(0.7);
  w.drone = 7.0;
  w.run(5);
  EXPECT_EQ(w.routes, 1);
}

TEST(FollowCore, FastTurnOfTheDroneIsAnsweredFast)
{
  // Seconds from the drone being start_gap behind the robot until the robot gives up its route.
  const auto delay = [](const double speed) {
    World w;
    w.fly(9.0);
    w.run(8);
    double since = -1.0;
    for (int i = 0; i < 200 && w.core->state() != State::STOPPING; ++i) {
      w.drone = std::max(2.5, w.drone - 0.1 * speed);
      w.step();
      if (since < 0.0 && w.drone < w.at() - Params{}.start_gap) since = w.t;
    }
    EXPECT_EQ(w.core->state(), State::STOPPING);
    return w.t - since;
  };
  EXPECT_LT(delay(1.8), 0.75);  // over the top of a pillar
  EXPECT_GT(delay(0.05), 0.85);  // slow drift: the full start_time
}
TEST(FollowCore, UsesTheLaneletItStandsOn)
{
  // two straight lanes along x, 30 m apart; the second one is entered at x = 100
  const auto straight = [](double x, double y) {
    return LanePath({{x, y + 1, 0}, {x + 20, y + 1, 0}}, {{x, y - 3, 0}, {x + 20, y - 3, 0}}, -0.5);
  };
  FollowCore core{Params{}};
  core.set_lanes({{1, straight(0, 0)}, {2, straight(100, 30)}}, "no map");
  core.set_link(-0.3, 0.0);
  core.set_route_state(2);
  core.set_auto_mode(true);
  double t = 100.0;
  const auto stand = [&](double x, double y, double drone_x) {
    std::optional<RouteRequest> route;
    for (int i = 0; i < 30; ++i) {
      t += 0.1;
      core.set_odometry(t, x, y, 0.0, 0.0);
      core.set_drone(t, drone_x, y);
      core.set_watchdog(t);
      const auto out = core.step(t);
      if (out.route) route = out.route;
    }
    return route;
  };
  EXPECT_FALSE(stand(5, 0, 9));
  EXPECT_EQ(core.lane_id(), 0);  // not enabled
  core.set_enabled(true, t);
  EXPECT_TRUE(stand(5, 0, 9));
  EXPECT_EQ(core.lane_id(), 1);
  core.set_enabled(false, t);
  stand(50, 15, 50);
  EXPECT_EQ(core.lane_id(), 0);
  core.set_enabled(true, t);
  EXPECT_FALSE(stand(50, 15, 55));  // between the sites
  EXPECT_EQ(core.reason(), "robot not on an inspection lanelet");
  core.set_enabled(false, t);
  core.set_enabled(true, t);
  EXPECT_TRUE(stand(110, 30, 105));
  EXPECT_EQ(core.lane_id(), 2);
  EXPECT_EQ(core.direction(), -1);
}
TEST(FollowCore, AroundAPillar)
{
  // 260 deg around a pillar at 3 m with straight ends: the two ends come close to each other
  std::vector<Point> l, r;
  double x = 0, y = 0, h = 0;
  const auto add = [&](double length, double k) {
    for (int i = 0; i < length / 0.1; ++i) {
      l.push_back({x - std::sin(h), y + std::cos(h), 0});
      r.push_back({x + 3 * std::sin(h), y - 3 * std::cos(h), 0});
      x += 0.1 * std::cos(h);
      y += 0.1 * std::sin(h);
      h += 0.1 * k;
    }
  };
  add(1.6, 0.0);
  add(2.8, -0.25);
  add(13.6, 1.0 / 3.0);
  add(2.8, -0.25);
  add(1.6, 0.0);
  const LanePath path(l, r, -0.5);
  for (double s = 0.0; s <= path.length(); s += 0.05) {
    const auto p = path.at(s).position;
    ASSERT_NEAR(path.project(p.x, p.y).first, s, 0.02);
    // position noise does not throw it to the other end
    ASSERT_NEAR(path.project(p.x + 0.3, p.y - 0.3).first, s, 0.7) << s;
  }
  // The drone flies on a circle of 1.5 m around the pillar, beside the lanelet, 350 deg: from one
  // side of the gap to the other side and back. Its place on the path never jumps to the other end.
  const auto half = path.at(path.length() / 2.0);
  const Point c{
    half.position.x - 3.0 * std::sin(half.yaw), half.position.y + 3.0 * std::cos(half.yaw), 0};
  const double a0 = half.yaw - M_PI_2;  // seen from the pillar
  double before = 4.0;
  for (int i = -350; i <= 350; ++i) {
    const double a = a0 + (175.0 - std::abs(i)) * M_PI / 180.0;
    const double noise = 0.2 * std::sin(0.9 * i);
    const double px = c.x + 1.5 * std::cos(a) + noise;
    const double py = c.y + 1.5 * std::sin(a) - noise;
    if (i == -350) before = path.project(px, py).first;
    const double s = path.project(px, py, before).first;
    ASSERT_LT(std::abs(s - before), 1.5) << i;
    before = s;
    if (i == 0) {
      ASSERT_GT(s, path.length() - 6.0);
    }
  }
  ASSERT_LT(before, 6.0);
}

TEST(FollowCore, LaneletsInARowAreOnePath)
{
  const auto straight = [](double x0, double x1, double y) {
    return LanePath({{x0, y + 1, 0}, {x1, y + 1, 0}}, {{x0, y - 1, 0}, {x1, y - 1, 0}}, 0.0);
  };
  auto path = straight(0, 6, 0);
  path.append(straight(6, 14, 0));
  EXPECT_NEAR(path.length(), 14.0, 1e-9);
  EXPECT_NEAR(path.project(9.0, 0.5).first, 9.0, 1e-9);
  EXPECT_NEAR(path.inside(9.0, 0.5), 0.5, 1e-9);
  EXPECT_THROW(path.append(straight(15, 20, 0)), std::invalid_argument);

  // Two lanelets lie over each other: the one the route leads to is taken.
  for (const int64_t id : {1, 2}) {
    FollowCore core{Params{}};
    core.set_lanes({{1, straight(0, 14, 0.0)}, {2, straight(0, 14, 0.4)}}, "no map");
    core.set_link(-0.3, 0.0);
    core.set_route_lane(id);
    core.set_enabled(true, 1.0);
    core.set_odometry(1.1, 6.0, 0.2, 0.0, 0.0);
    EXPECT_EQ(core.lane_id(), id);
  }
}

TEST(FollowCore, LapsAroundAPillar)
{
  // straight in, four laps of radius 2.5, straight out
  const double r = 2.5;
  std::vector<Point> left, right;
  std::optional<LanePath> row;
  const auto add = [&](double x, double y, double yaw) {
    left.push_back({x - .75 * std::sin(yaw), y + .75 * std::cos(yaw), 0});
    right.push_back({x + .75 * std::sin(yaw), y - .75 * std::cos(yaw), 0});
  };
  const auto piece = [&] {  // what was added is one lanelet
    const LanePath next(left, right, 0.0);
    if (row) {
      row->append(next);
    } else {
      row = next;
    }
    left.clear();
    right.clear();
  };
  for (int i = 0; i <= 14; ++i) add(-7 + .5 * i, -r, 0);
  piece();
  for (int k = 0; k < 48; ++k) {  // 12 lanelets a lap
    for (int i = 0; i <= 5; ++i) {
      const double a = (k + i / 5.0) * M_PI / 6;
      add(r * std::sin(a), -r * std::cos(a), a);
    }
    piece();
  }
  for (int i = 0; i <= 14; ++i) add(.5 * i, -r, 0);
  piece();
  const LanePath & path = *row;
  const double lap = 2 * M_PI * r;
  EXPECT_NEAR(path.length(), 14 + 4 * lap, .3);
  EXPECT_NEAR(path.project(r, 0, 7 + lap).first, 7 + 1.25 * lap, .1);  // the lap nearest to the hint

  FollowCore core{Params{}};
  core.set_lanes({{1, path}}, "no map");
  core.set_link(-0.3, 0.0);
  core.set_enabled(true, 0.0);
  core.set_auto_mode(true);
  core.set_route_state(2);
  // The drone circles 2.5 laps, then back 2 laps; the robot does what it is told to.
  double s = 4.0, v = 0.0, most = 0.0, angle = -M_PI / 2, turned = 0.0;
  int dir = 1, routes = 0;
  for (double t = 0; t < 260; t += .05) {
    const double w = t < 5 ? 0 : turned < 5 * M_PI && t < 120 ? .22 : t < 125 ? 0 : turned > M_PI ? -.22 : 0;
    angle += w * .05;
    turned += w * .05;
    const auto p = path.at(s);
    core.set_watchdog(t);
    core.set_odometry(t, p.position.x, p.position.y, p.yaw, v);
    core.set_drone(t, 1.0 * std::cos(angle), 1.0 * std::sin(angle));
    const auto out = core.step(t);
    if (out.route) {
      ++routes;
      dir = out.route->direction;
      core.set_route(true, true);
      core.set_route_state(4);
      core.set_route_result(out.route->generation, true, t);
    }
    v = dir * std::min(out.velocity_limit.value_or(0), std::abs(v) + .05);
    s += v * .05;
    if (t > 25) most = std::max(most, std::abs(7 + r * turned - s));
    if (std::abs(t - 119) < .02) {
      EXPECT_NEAR(s, 7 + 2.5 * lap, 1.2);
    }
  }
  EXPECT_EQ(routes, 2);
  EXPECT_LT(most, 2.0);  // start_gap, plus what the drone does in start_time
  EXPECT_NEAR(s, 7 + .5 * lap, 1.2);
}
