// Copyright 2026 azzamwildan462
// SPDX-License-Identifier: Apache-2.0
//
// The error of a real localization is not white: standing it wanders by millimetres, driving it
// wanders by centimetres, and it stays as it is when the robot stops.

#ifndef AUTOWARE__SIMPLE_PLANNING_SIMULATOR__LOCALIZATION_ERROR_HPP_
#define AUTOWARE__SIMPLE_PLANNING_SIMULATOR__LOCALIZATION_ERROR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>

namespace autoware::simulator::simple_planning_simulator
{
class LocalizationError
{
public:
  using Four = std::array<double, 4>;  // along the robot, to its left, up [m], yaw [rad]

  LocalizationError(const Four & standing, const Four & driving, const uint32_t seed)
  : standing_(standing), driving_(driving), random_(seed)
  {
  }

  /// one step; standard deviations are those given above
  Four update(const double dt, const double speed)
  {
    constexpr double standing_time = 2.0;  // [s]
    constexpr double driving_time = 3.0;   // [s] at 0.5 m/s
    step(slow_, dt / standing_time);
    step(drive_, dt / driving_time * std::min(std::abs(speed) / 0.5, 1.5));
    Four out{};
    for (size_t i = 0; i < 4; ++i) {
      out[i] = gain * (standing_[i] * slow_.y[i] + driving_[i] * drive_.y[i]);
    }
    return out;
  }

private:
  struct Walk
  {
    Four x{}, y{};
  };
  static constexpr double smooth = 1.5;                 // second stage, times faster than the first
  static constexpr double gain = 1.2909944487358056;    // sqrt((smooth + 1) / smooth)

  void step(Walk & w, const double rate)
  {
    const double keep = std::exp(-rate);
    for (size_t i = 0; i < 4; ++i) {
      w.x[i] = keep * w.x[i] + std::sqrt(1.0 - keep * keep) * gauss_(random_);
      w.y[i] += (1.0 - std::exp(-smooth * rate)) * (w.x[i] - w.y[i]);
    }
  }

  Four standing_, driving_;
  Walk slow_, drive_;
  std::mt19937 random_;
  std::normal_distribution<double> gauss_;
};
}  // namespace autoware::simulator::simple_planning_simulator

#endif  // AUTOWARE__SIMPLE_PLANNING_SIMULATOR__LOCALIZATION_ERROR_HPP_
