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

#include "autoware/low_obstacle_filter/low_obstacle_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

namespace autoware::low_obstacle_filter
{
namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// Uniform 2D grid over the crop region, filled by counting sort. Each cell lists the indices
// of the points falling in it. Used for both the tall-structure lookup and the clustering.
class Grid2D
{
public:
  Grid2D(double x_min, double y_min, double x_max, double y_max, double cell)
  : x_min_(x_min), y_min_(y_min), inv_cell_(1.0 / cell)
  {
    nx_ = std::max(1, static_cast<int>(std::ceil((x_max - x_min) * inv_cell_)));
    ny_ = std::max(1, static_cast<int>(std::ceil((y_max - y_min) * inv_cell_)));
  }

  int ix(float x) const
  {
    return std::clamp(static_cast<int>(std::floor((x - x_min_) * inv_cell_)), 0, nx_ - 1);
  }
  int iy(float y) const
  {
    return std::clamp(static_cast<int>(std::floor((y - y_min_) * inv_cell_)), 0, ny_ - 1);
  }
  int nx() const { return nx_; }
  int ny() const { return ny_; }

  void build(const std::vector<Point3> & pts)
  {
    const std::size_t n_cells = static_cast<std::size_t>(nx_) * ny_;
    start_.assign(n_cells + 1, 0);
    cell_of_.resize(pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const int c = iy(pts[i].y) * nx_ + ix(pts[i].x);
      cell_of_[i] = c;
      ++start_[c + 1];
    }
    for (std::size_t c = 0; c < n_cells; ++c) start_[c + 1] += start_[c];
    order_.resize(pts.size());
    std::vector<std::size_t> fill(start_.begin(), start_.end() - 1);
    for (std::size_t i = 0; i < pts.size(); ++i) order_[fill[cell_of_[i]]++] = i;
  }

  // indices [begin, end) into order() of the points of cell (cx, cy)
  std::size_t begin(int cx, int cy) const { return start_[cy * nx_ + cx]; }
  std::size_t end(int cx, int cy) const { return start_[cy * nx_ + cx + 1]; }
  const std::vector<std::size_t> & order() const { return order_; }
  int cell_of(std::size_t i) const { return cell_of_[i]; }

private:
  double x_min_;
  double y_min_;
  double inv_cell_;
  int nx_{1};
  int ny_{1};
  std::vector<std::size_t> start_;
  std::vector<int> cell_of_;
  std::vector<std::size_t> order_;
};

std::size_t find_root(std::vector<std::size_t> & parent, std::size_t a)
{
  while (parent[a] != a) {
    parent[a] = parent[parent[a]];
    a = parent[a];
  }
  return a;
}
}  // namespace

LowObstacleFilter::LowObstacleFilter(const Params & params)
{
  set_params(params);
}

void LowObstacleFilter::set_params(const Params & params)
{
  params_ = params;
  gnx_ = std::max(
    1, static_cast<int>(
         std::ceil((params_.crop_x_max - params_.crop_x_min) / params_.ground_cell_size)));
  gny_ = std::max(
    1, static_cast<int>(
         std::ceil((params_.crop_y_max - params_.crop_y_min) / params_.ground_cell_size)));
  const std::size_t n = static_cast<std::size_t>(gnx_) * gny_;
  cell_z_.assign(n, {});
  cell_ground_.assign(n, kNaN);
  local_ground_.assign(n, kNaN);
}

bool LowObstacleFilter::in_crop(const Point3 & p) const
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         p.x >= params_.crop_x_min && p.x < params_.crop_x_max && p.y >= params_.crop_y_min &&
         p.y < params_.crop_y_max && p.z >= params_.crop_z_min && p.z < params_.crop_z_max;
}

void LowObstacleFilter::build_ground_grid(const std::vector<Point3> & ground_source)
{
  for (auto & v : cell_z_) v.clear();
  const double inv = 1.0 / params_.ground_cell_size;
  for (const auto & p : ground_source) {
    if (!in_crop(p)) continue;
    const int cx = std::clamp(
      static_cast<int>(std::floor((p.x - params_.crop_x_min) * inv)), 0, gnx_ - 1);
    const int cy = std::clamp(
      static_cast<int>(std::floor((p.y - params_.crop_y_min) * inv)), 0, gny_ - 1);
    cell_z_[cy * gnx_ + cx].push_back(p.z);
  }
  const double pct = std::clamp(params_.ground_percentile, 0.0, 1.0);
  for (std::size_t c = 0; c < cell_z_.size(); ++c) {
    auto & z = cell_z_[c];
    if (static_cast<int>(z.size()) < std::max(1, params_.ground_min_points_per_cell)) {
      cell_ground_[c] = kNaN;
      continue;
    }
    const std::size_t k = static_cast<std::size_t>(std::floor(pct * (z.size() - 1)));
    std::nth_element(z.begin(), z.begin() + k, z.end());
    cell_ground_[c] = z[k];
  }
  const int r = std::max(0, params_.ground_search_cells);
  for (int cy = 0; cy < gny_; ++cy) {
    for (int cx = 0; cx < gnx_; ++cx) {
      float best = kNaN;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int x = cx + dx;
          const int y = cy + dy;
          if (x < 0 || y < 0 || x >= gnx_ || y >= gny_) continue;
          const float g = cell_ground_[y * gnx_ + x];
          if (std::isnan(g)) continue;
          if (std::isnan(best) || g < best) best = g;
        }
      }
      // Use the cell's own ground unless it sticks out of the surface around it, which is
      // what a body covering the whole cell looks like. "Sticks out" is measured against the
      // mean of two opposite neighbours (a discrete second derivative): on a plane of any
      // slope that mean equals the own value, so ramps, crests and dips stay ground, while a
      // bump narrower than the window stands above it. The smallest pair mean over the 4
      // axes is used, so a body is raised as soon as one axis sees across it. Without a
      // complete pair the old test against the neighbourhood minimum is used.
      const float own = cell_ground_[cy * gnx_ + cx];
      if (!std::isnan(own)) {
        float ref = kNaN;
        if (r > 0) {
          static constexpr int kAxes[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
          for (const auto & a : kAxes) {
            const int x0 = cx - a[0] * r;
            const int y0 = cy - a[1] * r;
            const int x1 = cx + a[0] * r;
            const int y1 = cy + a[1] * r;
            if (x0 < 0 || x1 < 0 || x0 >= gnx_ || x1 >= gnx_) continue;
            if (y0 < 0 || y1 < 0 || y0 >= gny_ || y1 >= gny_) continue;
            const float g0 = cell_ground_[y0 * gnx_ + x0];
            const float g1 = cell_ground_[y1 * gnx_ + x1];
            if (std::isnan(g0) || std::isnan(g1)) continue;
            const float m = 0.5f * (g0 + g1);
            if (std::isnan(ref) || m < ref) ref = m;
          }
        }
        if (std::isnan(ref)) ref = best;
        if (own - ref <= static_cast<float>(params_.ground_max_step)) {
          // The low percentile of a sloped cell sits near its downhill edge, below the surface
          // at the cell centre by ~ cell_size / 2 * slope (6-7 cm at 15 deg). Points on the
          // slope then stand above min_height and chain to anything tall beside the path.
          // Raise the cell by that much; the slope comes from the opposite neighbours, whose
          // equal bias cancels in the difference.
          const auto slope = [&](int ax, int ay) {
            const int x0 = cx - ax * r;
            const int y0 = cy - ay * r;
            const int x1 = cx + ax * r;
            const int y1 = cy + ay * r;
            if (r <= 0 || x0 < 0 || y0 < 0 || x1 >= gnx_ || y1 >= gny_) return 0.0F;
            const float g0 = cell_ground_[y0 * gnx_ + x0];
            const float g1 = cell_ground_[y1 * gnx_ + x1];
            if (std::isnan(g0) || std::isnan(g1)) return 0.0F;
            return std::fabs(g1 - g0) / static_cast<float>(2 * r * params_.ground_cell_size);
          };
          const float half = 0.5F * static_cast<float>(params_.ground_cell_size);
          best = own + static_cast<float>(params_.ground_slope_correction) * half *
                         (slope(1, 0) + slope(0, 1));
        }
      }
      local_ground_[cy * gnx_ + cx] = best;
    }
  }
}

float LowObstacleFilter::local_ground(float x, float y) const
{
  // Bilinear interpolation between the ground values of the 4 nearest cell centres: with a
  // single cell value the ground steps by cell_size * slope at every cell border.
  const double inv = 1.0 / params_.ground_cell_size;
  const double fx = (x - params_.crop_x_min) * inv - 0.5;
  const double fy = (y - params_.crop_y_min) * inv - 0.5;
  const int x0 = static_cast<int>(std::floor(fx));
  const int y0 = static_cast<int>(std::floor(fy));
  const double tx = fx - x0;
  const double ty = fy - y0;
  double sum = 0.0;
  double wsum = 0.0;
  for (int dy = 0; dy <= 1; ++dy) {
    for (int dx = 0; dx <= 1; ++dx) {
      const int cx = std::clamp(x0 + dx, 0, gnx_ - 1);
      const int cy = std::clamp(y0 + dy, 0, gny_ - 1);
      const float g = local_ground_[cy * gnx_ + cx];
      if (std::isnan(g)) continue;
      const double w = (dx ? tx : 1.0 - tx) * (dy ? ty : 1.0 - ty);
      sum += w * g;
      wsum += w;
    }
  }
  if (wsum > 1e-6) return static_cast<float>(sum / wsum);
  // only zero-weight corners are known: use the cell the point is in
  const int cx =
    std::clamp(static_cast<int>(std::floor((x - params_.crop_x_min) * inv)), 0, gnx_ - 1);
  const int cy =
    std::clamp(static_cast<int>(std::floor((y - params_.crop_y_min) * inv)), 0, gny_ - 1);
  const float g = local_ground_[cy * gnx_ + cx];
  return std::isnan(g) ? static_cast<float>(params_.ground_fallback_z) : g;
}

std::vector<Point3> LowObstacleFilter::filter(
  const std::vector<Point3> & ground_source, const std::vector<Point3> & obstacles, Stats * stats)
{
  Stats st;
  st.ground_source_points = ground_source.size();
  st.obstacle_points = obstacles.size();

  build_ground_grid(ground_source);

  // 1. heights above the local ground; split into tall and candidate points
  std::vector<Point3> tall;
  std::vector<Point3> cand;
  std::vector<float> cand_h;
  tall.reserve(obstacles.size() / 4);
  cand.reserve(obstacles.size());
  cand_h.reserve(obstacles.size());
  for (const auto & p : obstacles) {
    if (!in_crop(p)) continue;
    const float h = p.z - local_ground(p.x, p.y);
    if (h > params_.max_height) continue;
    if (h > params_.tall_height) {
      tall.push_back(p);
    } else if (h > params_.candidate_min_height) {
      cand.push_back(p);
      cand_h.push_back(h);
    }
  }

  // 2. drop candidates standing under a tall structure
  if (!tall.empty() && !cand.empty() && params_.column_radius > 0.0) {
    Grid2D tg(
      params_.crop_x_min, params_.crop_y_min, params_.crop_x_max, params_.crop_y_max,
      params_.column_radius);
    tg.build(tall);
    const float r2 = static_cast<float>(params_.column_radius * params_.column_radius);
    std::size_t w = 0;
    for (std::size_t i = 0; i < cand.size(); ++i) {
      const auto & p = cand[i];
      const int cx = tg.ix(p.x);
      const int cy = tg.iy(p.y);
      bool covered = false;
      for (int dy = -1; dy <= 1 && !covered; ++dy) {
        for (int dx = -1; dx <= 1 && !covered; ++dx) {
          const int x = cx + dx;
          const int y = cy + dy;
          if (x < 0 || y < 0 || x >= tg.nx() || y >= tg.ny()) continue;
          for (std::size_t k = tg.begin(x, y); k < tg.end(x, y); ++k) {
            const auto & t = tall[tg.order()[k]];
            const float ddx = t.x - p.x;
            const float ddy = t.y - p.y;
            if (ddx * ddx + ddy * ddy <= r2) {
              covered = true;
              break;
            }
          }
        }
      }
      if (covered) {
        ++st.removed_by_column;
        continue;
      }
      cand[w] = cand[i];
      cand_h[w] = cand_h[i];
      ++w;
    }
    cand.resize(w);
    cand_h.resize(w);
  }
  st.candidate_points = cand.size();

  std::vector<Point3> out;
  if (cand.empty()) {
    if (stats) *stats = st;
    return out;
  }

  // 3. xy euclidean clustering: grid hash + union-find
  Grid2D cg(
    params_.crop_x_min, params_.crop_y_min, params_.crop_x_max, params_.crop_y_max,
    params_.cluster_tolerance);
  cg.build(cand);
  std::vector<std::size_t> parent(cand.size());
  std::iota(parent.begin(), parent.end(), 0);
  const float tol2 = static_cast<float>(params_.cluster_tolerance * params_.cluster_tolerance);
  const auto & ord = cg.order();
  for (int cy = 0; cy < cg.ny(); ++cy) {
    for (int cx = 0; cx < cg.nx(); ++cx) {
      const std::size_t b0 = cg.begin(cx, cy);
      const std::size_t e0 = cg.end(cx, cy);
      if (b0 == e0) continue;
      // own cell + half of the neighbours, so every cell pair is visited once
      static constexpr int kNb[5][2] = {{0, 0}, {1, 0}, {-1, 1}, {0, 1}, {1, 1}};
      for (const auto & nb : kNb) {
        const int x = cx + nb[0];
        const int y = cy + nb[1];
        if (x < 0 || y < 0 || x >= cg.nx() || y >= cg.ny()) continue;
        const bool same = (nb[0] == 0 && nb[1] == 0);
        const std::size_t b1 = cg.begin(x, y);
        const std::size_t e1 = cg.end(x, y);
        for (std::size_t a = b0; a < e0; ++a) {
          const std::size_t ia = ord[a];
          for (std::size_t b = same ? a + 1 : b1; b < e1; ++b) {
            const std::size_t ib = ord[b];
            const float dx = cand[ia].x - cand[ib].x;
            const float dy = cand[ia].y - cand[ib].y;
            if (dx * dx + dy * dy > tol2) continue;
            const std::size_t ra = find_root(parent, ia);
            const std::size_t rb = find_root(parent, ib);
            if (ra != rb) parent[ra] = rb;
          }
        }
      }
    }
  }

  // 4. per-cluster size and top height
  std::vector<std::size_t> root(cand.size());
  std::vector<int> count(cand.size(), 0);
  std::vector<float> top(cand.size(), -std::numeric_limits<float>::infinity());
  for (std::size_t i = 0; i < cand.size(); ++i) {
    root[i] = find_root(parent, i);
    ++count[root[i]];
    top[root[i]] = std::max(top[root[i]], cand_h[i]);
  }
  std::vector<char> keep(cand.size(), 0);
  for (std::size_t i = 0; i < cand.size(); ++i) {
    if (root[i] != i) continue;
    ++st.clusters;
    if (
      count[i] >= params_.min_cluster_points && top[i] > params_.min_height &&
      top[i] <= params_.max_cluster_top_height) {
      keep[i] = 1;
      ++st.kept_clusters;
    }
  }
  out.reserve(cand.size());
  for (std::size_t i = 0; i < cand.size(); ++i) {
    if (keep[root[i]] && cand_h[i] > params_.min_height) out.push_back(cand[i]);
  }
  st.output_points = out.size();
  if (stats) *stats = st;
  return out;
}

}  // namespace autoware::low_obstacle_filter
