// From where drone and robot are now to the end of the next inspection: the flight and the path that belongs to it.
#pragma once
#include "drone_transit.hpp"

#include <atomic>
#include <functional>
#include <future>

namespace cable
{
struct Transfer { std::vector<Drone> flight; std::vector<Step> steps; size_t begin = 0; int way = -1; double bad = 1e9; std::string why = "no way for the drone to the target"; };      // begin: first sample of the inspection; bad: 0: all of it can be done

/// goal: where the robot should end, or empty. either: the flight must also be right for a robot that stands there the other way round.
/// together: so many ways are looked at at the same time; the result does not depend on it.
inline Transfer make_transfer(const Transit & transit, Planner & planner, const Drone & from, const std::vector<Drone> & inspection, const std::vector<double> & start, const std::vector<double> & goal = {}, bool either = false, size_t together = 4)
{
  constexpr size_t N = sizeof(Transit::WAYS) / sizeof(Transit::WAYS[0]); Transfer best; std::vector<double> arrive; bool asked = false; const double room = planner.body_min(); std::vector<Planner> P(std::max<size_t>(together, 1), planner);
  const auto one = [&](Planner & q, const int way) {
    Transfer t; t.way = way; t.flight = transit.way(from, inspection.front(), start, way, arrive); if (t.flight.empty()) return t;
    t.begin = t.flight.size() - 1; for (const auto & d : inspection) if (std::hypot(t.flight.back().x - d.x, t.flight.back().y - d.y, t.flight.back().z - d.z) > .05) t.flight.push_back(d);
    q.inspection(t.flight, t.begin);
    try { t.steps = q.plan(t.flight, start, goal); t.bad = q.faults(t.steps, t.flight, goal); } catch (const std::runtime_error & e) { t.steps.clear(); t.why = e.what(); return t; }
    if (either) { double b = 9; try { b = q.faults(q.plan(t.flight, q.turned(start), goal), t.flight, goal); } catch (const std::runtime_error &) {} t.bad += b; }
    return t;
  };
  // The robot never stands exactly where it was planned to: a few cm can close a narrow place. Then nearer to the edge, still inside the area.
  for (const double least : {room, .1, .04}) {
    if (least > room) continue;
    for (auto & q : P) q.body_min(least);
    for (size_t i = 0; i < N;) {
      std::vector<std::future<Transfer>> F; std::atomic<bool> stop{false}; if (i + P.size() > 2 && !asked) { asked = true; try { P[0].stop = nullptr; P[0].inspection(inspection, 0); const auto e = P[0].plan(inspection, {}, goal); if (P[0].faults(e, inspection, goal) <= 0) arrive = {e.front().x, e.front().y, e.front().yaw}; } catch (const std::runtime_error &) {} }
      for (size_t k = 0; k < P.size() && i < N; ++k, ++i) { P[k].stop = &stop; F.push_back(std::async(std::launch::async, one, std::ref(P[k]), Transit::WAYS[i])); }
      for (auto & f : F) {
        Transfer t = f.get(); if (best.bad <= 0) continue;
        if (t.steps.empty()) { if (best.steps.empty() && !t.flight.empty()) best.why = t.why; } else if (t.bad < best.bad) best = std::move(t);
        if (best.bad <= 0) stop = true;      // the ones after it are not needed any more
      }
      if (best.bad <= 0) return best;
    }
  }
  return best;
}

/// The same for a flight that is fixed, transit and inspection: only the path of the robot is searched.
/// next: how the flight goes on after it. The robot then ends where it can follow that too; its path is cut at the end of flight.
inline Transfer follow_flight(Planner planner, std::vector<Drone> flight, const size_t begin, const std::vector<double> & start, const std::vector<double> & goal = {}, const std::vector<Drone> & next = {})
{
  planner.inspection(flight, begin); const int own = flight.size(); const auto all = flight; if (goal.empty()) flight.insert(flight.end(), next.begin(), next.end());
  Transfer best; best.flight = all; best.begin = begin; best.why = "no path of the robot for this flight"; const double room = planner.body_min();
  for (const double least : {room, .1, .04}) {
    if (least > room) continue;
    planner.body_min(least);
    try { auto s = planner.plan(flight, start, goal); const double bad = planner.faults(s, flight, goal); if (bad < best.bad) { best.bad = bad; best.steps = std::move(s); } } catch (const std::runtime_error & e) { if (best.steps.empty()) best.why = e.what(); }
    if (best.bad <= 0) break;
  }
  while (best.steps.size() > 2 && best.steps.back().k >= own) best.steps.pop_back();
  return best;
}
}  // namespace cable
