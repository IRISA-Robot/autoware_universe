// The maps of the planner, made from what Autoware has loaded: the lanelets (area and directions) and the pointcloud map.
#pragma once
#include "cable_path.hpp"

#include <array>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace cable
{
struct Lane { std::vector<std::array<double, 3>> left, right; bool direction; };      // direction: false: only area

class Maps
{
public:
  Grid2 floor{};      // to the edge of the area
  Grid2 known{};      // to the nearest thing of the map
  Grid3 space{};
  Lanes lanes;
  double area = 0;    // [m2]
  int parts = 0;      // of the area; only the largest is used

  /// points: x, y, z of the pointcloud map
  static Maps make(const std::vector<Lane> & all, const std::vector<std::array<float, 3>> & points)
  {
    Maps m; double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (const auto & l : all) for (const auto * s : {&l.left, &l.right}) for (const auto & p : *s) { x0 = std::min(x0, p[0]); y0 = std::min(y0, p[1]); x1 = std::max(x1, p[0]); y1 = std::max(y1, p[1]); }
    if (all.empty() || !(x1 - x0 < 300) || !(y1 - y0 < 300)) throw std::runtime_error("no usable lanelets with inspection_area=yes");
    constexpr double EDGE = 5, R = .05, S = .1; x0 = std::floor(x0 - EDGE); y0 = std::floor(y0 - EDGE); const int nx = std::ceil((x1 + EDGE - x0) / R), ny = std::ceil((y1 + EDGE - y0) / R); const size_t N = size_t(nx) * ny;
    // area: all lanelets together
    std::vector<uint8_t> in(N, 0); std::vector<uint16_t> dir(N, 0); std::vector<float> height(N, NAN);
    for (const auto & l : all) {
      std::vector<std::array<double, 3>> q = l.left; q.insert(q.end(), l.right.rbegin(), l.right.rend()); const auto mid = middle(l);
      double ax = 1e9, ay = 1e9, bx = -1e9, by = -1e9, z = 0; for (const auto & p : q) { ax = std::min(ax, p[0]); ay = std::min(ay, p[1]); bx = std::max(bx, p[0]); by = std::max(by, p[1]); z += p[2] / q.size(); }
      for (int j = (ay - y0) / R; j <= (by - y0) / R; ++j) for (int i = (ax - x0) / R; i <= (bx - x0) / R; ++i) {
        const double x = x0 + (i + .5) * R, y = y0 + (j + .5) * R; if (!inside(q, x, y)) continue;
        const size_t c = size_t(j) * nx + i; in[c] = 1; height[c] = z; if (l.direction) dir[c] |= axis(mid, x, y); }
    }
    in = less(distance2(in, nx, ny, true), .06 / R, true); in = less(distance2(in, nx, ny, false), .06 / R, false);      // seams between neighbours are no edge
    // things in the map, above the floor there
    const auto up = nearest(height, nx, ny); std::vector<int> seen(N, 0);
    for (const auto & p : points) { const int i = std::floor((p[0] - x0) / R), j = std::floor((p[1] - y0) / R); if (i < 0 || j < 0 || i >= nx || j >= ny) continue; const float h = p[2] - up[size_t(j) * nx + i]; if (h > .15F && h < 2.F) ++seen[size_t(j) * nx + i]; }
    // what stands inside the area is never 'known': the area is drawn free, so there it is noise of the map, and a person there must be seen
    const auto deep = distance2(in, nx, ny, false); std::vector<uint8_t> thing(N, 0);
    for (int j = 1; j + 1 < ny; ++j) for (int i = 1; i + 1 < nx; ++i) { const size_t c = size_t(j) * nx + i; if (!seen[c] || deep[c] > 0.F) continue; int n = 0; for (int v = -1; v <= 1; ++v) for (int u = -1; u <= 1; ++u) n += seen[c + v * nx + u]; thing[c] = n >= 6; }
    m.known = {x0, y0, R, nx, ny, root(distance2(thing, nx, ny, true), R)};
    m.parts = clean(in, nx, ny, R, m.known);
    m.floor = {x0, y0, R, nx, ny, root(distance2(in, nx, ny, false), R)}; for (const auto c : in) m.area += c * R * R;
    m.lanes.x0 = x0; m.lanes.y0 = y0; m.lanes.res = R; m.lanes.nx = nx; m.lanes.ny = ny; m.lanes.d = std::move(dir);
    m.space = make_space(points, x0, y0, S, std::ceil(nx * R / S), std::ceil(ny * R / S));
    return m;
  }

private:
  using Line = std::vector<std::array<double, 3>>;
  static bool inside(const Line & q, double x, double y)
  {
    bool r = false; for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++) if ((q[i][1] > y) != (q[j][1] > y) && x < (q[j][0] - q[i][0]) * (y - q[i][1]) / (q[j][1] - q[i][1]) + q[i][0]) r = !r;
    return r;
  }
  static Line even(const Line & q, size_t n)
  {
    std::vector<double> s{0}; for (size_t i = 1; i < q.size(); ++i) s.push_back(s.back() + std::hypot(q[i][0] - q[i - 1][0], q[i][1] - q[i - 1][1])); Line r;
    for (size_t k = 0, i = 1; k < n; ++k) { const double t = s.back() * k / (n - 1); while (i + 1 < q.size() && s[i] < t) ++i; const double u = std::clamp((t - s[i - 1]) / std::max(s[i] - s[i - 1], 1e-9), 0., 1.); r.push_back({q[i - 1][0] + u * (q[i][0] - q[i - 1][0]), q[i - 1][1] + u * (q[i][1] - q[i - 1][1]), 0}); }
    return r;
  }
  static Line middle(const Lane & l) { const size_t n = std::max<size_t>({l.left.size(), l.right.size(), 2}); auto a = l.left.size() == n ? l.left : even(l.left, n); const auto b = l.right.size() == n ? l.right : even(l.right, n); for (size_t i = 0; i < n; ++i) for (int k = 0; k < 2; ++k) a[i][k] = (a[i][k] + b[i][k]) / 2; return a; }
  static uint16_t axis(const Line & m, double x, double y)      // direction of the nearest piece
  {
    double best = 1e18, w = 0; for (size_t i = 1; i < m.size(); ++i) { const double dx = m[i][0] - m[i - 1][0], dy = m[i][1] - m[i - 1][1]; if (std::hypot(dx, dy) < 1e-3) continue; const double u = (m[i][0] + m[i - 1][0]) / 2 - x, v = (m[i][1] + m[i - 1][1]) / 2 - y, d = u * u + v * v; if (d < best) { best = d; w = std::atan2(dy, dx); } }
    return best > 1e17 ? 0 : 1 << (int(std::floor(w / M_PI * 12 + 1200)) % 12);
  }
  /// squared distance along one line [cells], in place (Felzenszwalb)
  static void line(float * d, int n, int step, std::vector<float> & f, std::vector<int> & v, std::vector<double> & z)
  {
    for (int i = 0; i < n; ++i) f[i] = d[size_t(i) * step];
    int k = -1; const auto at = [&](int p, int q) { return ((double(f[q]) + double(q) * q) - (double(f[p]) + double(p) * p)) / (2. * (q - p)); };
    for (int q = 0; q < n; ++q) { if (f[q] >= 1e9F) continue; while (k >= 0 && at(v[k], q) <= z[k]) --k; z[k + 1] = k < 0 ? -1e30 : at(v[k], q); v[++k] = q; }
    if (k < 0) return;
    for (int q = 0, i = 0; q < n; ++q) { while (i < k && z[i + 1] < q) ++i; d[size_t(q) * step] = float(double(q - v[i]) * (q - v[i]) + f[v[i]]); }
  }
  static std::vector<float> distance2(const std::vector<uint8_t> & g, int nx, int ny, bool to_set, int nz = 1)      // to the nearest cell that is set / not set
  {
    std::vector<float> d(g.size()); for (size_t i = 0; i < g.size(); ++i) d[i] = (g[i] != 0) == to_set ? 0.F : 1e10F;
    const int n = std::max({nx, ny, nz}); std::vector<float> f(n); std::vector<int> v(n + 1); std::vector<double> z(n + 2);
    for (int k = 0; k < nz; ++k) { float * s = d.data() + size_t(k) * nx * ny; for (int j = 0; j < ny; ++j) line(s + size_t(j) * nx, nx, 1, f, v, z); for (int i = 0; i < nx; ++i) line(s + i, ny, nx, f, v, z); }
    if (nz > 1) for (size_t i = 0; i < size_t(nx) * ny; ++i) line(d.data() + i, nz, nx * ny, f, v, z);
    return d;
  }
  static std::vector<float> root(std::vector<float> d, double r) { for (auto & v : d) v = std::min<float>(std::sqrt(v) * r, 99.F); return d; }
  static std::vector<uint8_t> less(const std::vector<float> & d, double r, bool yes) { std::vector<uint8_t> g(d.size()); for (size_t i = 0; i < d.size(); ++i) g[i] = (d[i] <= r * r) == yes; return g; }
  static std::vector<float> nearest(const std::vector<float> & h, int nx, int ny)      // height of the nearest lanelet, spread from cell to cell
  {
    auto r = h; std::queue<int> q; for (size_t i = 0; i < r.size(); ++i) if (!std::isnan(r[i])) q.push(i);
    while (!q.empty()) { const int c = q.front(), i = c % nx, j = c / nx; q.pop(); for (const auto & [u, v] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) { if (i + u < 0 || j + v < 0 || i + u >= nx || j + v >= ny) continue; const int o = c + v * nx + u; if (std::isnan(r[o])) { r[o] = r[c]; q.push(o); } } }
    return r;
  }
  /// The largest piece only, and without holes that are no thing. Returns the number of pieces.
  static int clean(std::vector<uint8_t> & in, int nx, int ny, double r, const Grid2 & known)
  {
    std::vector<int> id(in.size(), -1); std::vector<std::vector<int>> piece; std::vector<bool> thing;
    for (size_t s = 0; s < in.size(); ++s) { if (id[s] >= 0) continue; piece.push_back({int(s)}); thing.push_back(false); id[s] = piece.size() - 1; auto & p = piece.back();
      for (size_t k = 0; k < p.size(); ++k) { const int c = p[k], i = c % nx, j = c / nx; if (known.d[c] < .4F) thing.back() = true; for (const auto & [u, v] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) { if (i + u < 0 || j + v < 0 || i + u >= nx || j + v >= ny) continue; const int o = c + v * nx + u; if (id[o] < 0 && in[o] == in[c]) { id[o] = id[s]; p.push_back(o); } } } }
    size_t big = 0; int best = -1, n = 0;
    for (size_t k = 0; k < piece.size(); ++k) { if (!in[piece[k][0]]) { if (piece[k].size() * r * r < .15 && !thing[k]) for (int c : piece[k]) in[c] = 2; } else { ++n; if (piece[k].size() > big) { big = piece[k].size(); best = k; } } }
    for (size_t c = 0; c < in.size(); ++c) in[c] = in[c] == 2 || (in[c] && id[c] == best);
    return n;
  }
  static Grid3 make_space(const std::vector<std::array<float, 3>> & points, double x0, double y0, double r, int nx, int ny)
  {
    constexpr double Z0 = .5; constexpr int NZ = 65; const size_t N = size_t(nx) * ny * NZ; std::vector<std::vector<int>> cell; std::vector<int> n(N, 0); std::vector<std::pair<size_t, int>> at;
    for (size_t i = 0; i < points.size(); ++i) { const int a = std::floor((points[i][0] - x0) / r), b = std::floor((points[i][1] - y0) / r), c = std::floor((points[i][2] - Z0) / r); if (a < 0 || b < 0 || c < 0 || a >= nx || b >= ny || c >= NZ) continue; const size_t k = (size_t(c) * ny + b) * nx + a; ++n[k]; at.push_back({k, int(i)}); }
    std::vector<uint8_t> g(N, 0); std::sort(at.begin(), at.end());      // a point counts when there are 3 more within .15 m
    const auto count = [&](size_t k, const std::array<float, 3> & p, int & have) { for (auto i = std::lower_bound(at.begin(), at.end(), std::pair<size_t, int>{k, -1}); i != at.end() && i->first == k && have < 4; ++i) { const auto & q = points[i->second]; const float dx = q[0] - p[0], dy = q[1] - p[1], dz = q[2] - p[2]; have += dx * dx + dy * dy + dz * dz <= .0225F; } };
    for (const auto & [k, i] : at) { if (g[k]) continue; int have = 0; count(k, points[i], have); const int a = k % nx, b = k / nx % ny, c = k / nx / ny;
      for (int w = -2; w <= 2 && have < 4; ++w) for (int v = -2; v <= 2 && have < 4; ++v) for (int u = -2; u <= 2 && have < 4; ++u) { if ((!u && !v && !w) || a + u < 0 || b + v < 0 || c + w < 0 || a + u >= nx || b + v >= ny || c + w >= NZ) continue; const size_t o = (size_t(c + w) * ny + b + v) * nx + a + u; if (n[o]) count(o, points[i], have); }
      if (have >= 4) g[k] = 1; }
    return {x0, y0, Z0, r, nx, ny, NZ, root(distance2(g, nx, ny, true, NZ), r)};
  }
};
}  // namespace cable
