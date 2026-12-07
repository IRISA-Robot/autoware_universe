// Copyright 2026 IRISA
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef AUTOWARE__LOW_OBSTACLE_FILTER__LOW_OBSTACLE_FILTER_HPP_
#define AUTOWARE__LOW_OBSTACLE_FILTER__LOW_OBSTACLE_FILTER_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::low_obstacle_filter
{

// Map-independent detector for obstacles that sit low on the ground (a person lying down,
// a dropped box). Those are erased by compare-map segmentation whenever the pointcloud map
// is sparse or noisy near the ground, so this filter decides everything from the live scan:
//
//   1. local ground: low percentile of all points (ground included) per grid cell; a cell
//      standing more than ground_max_step above the mean of two opposite neighbours (a body
//      covering it; a ramp, crest or dip keeps that mean near its own value) takes the
//      neighbourhood minimum instead; other cells are raised by the slope bias of the
//      percentile (ground_slope_correction);
//   2. height of every non-ground point above that local ground;
//   3. points standing under a tall live structure (pole, wall, rack, a standing person's
//      torso) are dropped: tall things are already handled by the object pipeline, and their
//      bottoms are what would otherwise cause false stops in narrow passages;
//   4. the remaining low points are clustered, and a cluster is kept when its top is between
//      min_height and max_cluster_top_height above the ground. Speed bumps and ground noise
//      stay below min_height.
//
// All coordinates are in a z-up frame attached to the robot (base_link).

struct Point3
{
  float x;
  float y;
  float z;
};

struct Params
{
  // region processed around the robot [m]
  double crop_x_min{-8.0};
  double crop_x_max{8.0};
  double crop_y_min{-4.0};
  double crop_y_max{4.0};
  double crop_z_min{-2.0};
  double crop_z_max{3.0};

  // local ground estimation
  double ground_cell_size{0.5};            // [m]
  double ground_percentile{0.05};          // [0-1] of the z values in a cell
  int ground_min_points_per_cell{3};       // cells with fewer points have no ground estimate
  int ground_search_cells{1};              // neighbourhood half width in cells (1 -> 3x3)
  double ground_fallback_z{0.0};           // used when no ground cell is found nearby [m]
  double ground_max_step{0.1};             // own cell higher than the lowest mean of two opposite
                                           // neighbours by more than this is taken as covered
                                           // (body) [m]
  double ground_slope_correction{0.8};     // a sloped cell is raised by this * cell_size / 2 *
                                           // slope (its low percentile lies downhill) [-]

  // height classes (above the local ground) [m]
  double candidate_min_height{0.03};       // points below this are ignored entirely
  double min_height{0.12};                 // output points / cluster top must exceed this
  double tall_height{1.0};                 // points above this mark a tall structure
  double max_height{2.5};                  // points above this are ignored (overhangs)
  double max_cluster_top_height{1.0};      // clusters whose top is higher are dropped

  // tall structure column removal [m]
  double column_radius{0.1};

  // clustering
  double cluster_tolerance{0.3};           // [m], xy distance
  int min_cluster_points{5};
};

struct Stats
{
  std::size_t ground_source_points{0};
  std::size_t obstacle_points{0};
  std::size_t candidate_points{0};
  std::size_t removed_by_column{0};
  std::size_t clusters{0};
  std::size_t kept_clusters{0};
  std::size_t output_points{0};
};

class LowObstacleFilter
{
public:
  explicit LowObstacleFilter(const Params & params);

  void set_params(const Params & params);
  const Params & params() const { return params_; }

  // ground_source: every point of the scan, ground included.
  // obstacles: the non-ground points (output of ground segmentation), same frame.
  // Returns the low-obstacle points, in the input frame.
  std::vector<Point3> filter(
    const std::vector<Point3> & ground_source, const std::vector<Point3> & obstacles,
    Stats * stats = nullptr);

  // Local ground only (used by other modules, e.g. AEB v2): build the ground grid from
  // `ground_source` (every point of the scan, ground included) and query it. Positions outside
  // the crop or without a nearby ground estimate return ground_fallback_z.
  void update_ground(const std::vector<Point3> & ground_source) { build_ground_grid(ground_source); }
  float ground_height(float x, float y) const { return local_ground(x, y); }

private:
  bool in_crop(const Point3 & p) const;
  void build_ground_grid(const std::vector<Point3> & ground_source);
  float local_ground(float x, float y) const;

  Params params_;

  // ground grid
  int gnx_{0};
  int gny_{0};
  std::vector<std::vector<float>> cell_z_;
  std::vector<float> cell_ground_;   // percentile per cell, NaN if unknown
  std::vector<float> local_ground_;  // own cell, or neighbourhood min if covered; NaN if unknown
};

}  // namespace autoware::low_obstacle_filter

#endif  // AUTOWARE__LOW_OBSTACLE_FILTER__LOW_OBSTACLE_FILTER_HPP_
