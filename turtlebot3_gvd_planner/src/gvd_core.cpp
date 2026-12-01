#include "turtlebot3_gvd_planner/gvd_core.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <queue>

namespace turtlebot3_gvd_planner
{

namespace
{
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr int kDx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr int kDy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};
}  // namespace

bool GVDCore::isSite(int i) const
{
  const uint8_t c = cost_[i];
  if (c == p_.unknown_cost) {
    return p_.unknown_is_obstacle;
  }
  return c >= p_.lethal_cost;
}

bool GVDCore::traversableIdx(int i) const
{
  const uint8_t c = cost_[i];
  if (c == p_.unknown_cost) {
    return p_.allow_unknown;
  }
  return c < p_.lethal_cost;
}

bool GVDCore::traversable(int x, int y) const
{
  return inBounds(x, y) && traversableIdx(idx(x, y));
}

void GVDCore::compute(int width, int height, const uint8_t * costs, const GVDParams & params)
{
  w_ = width;
  h_ = height;
  p_ = params;
  const int n = w_ * h_;
  cost_.assign(costs, costs + n);
  dist_.assign(n, kInf);
  nearest_.assign(n, -1);
  gvd_.assign(n, 0);

  // Brushfire: Dijkstra where each cell inherits its parent's nearest obstacle cell and
  // takes the true Euclidean distance to it (approximate EDT, error < 1 cell).
  using QE = std::pair<float, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
  for (int i = 0; i < n; ++i) {
    if (isSite(i)) {
      dist_[i] = 0.0f;
      nearest_[i] = i;
      pq.emplace(0.0f, i);
    }
  }
  while (!pq.empty()) {
    const auto [d, i] = pq.top();
    pq.pop();
    if (d > dist_[i]) {
      continue;
    }
    const int x = i % w_, y = i / w_;
    const int o = nearest_[i];
    const int ox = o % w_, oy = o / w_;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + kDx8[k], ny = y + kDy8[k];
      if (!inBounds(nx, ny)) {
        continue;
      }
      const int j = idx(nx, ny);
      const float nd = std::hypot(static_cast<float>(nx - ox), static_cast<float>(ny - oy));
      if (nd + 1e-4f < dist_[j]) {
        dist_[j] = nd;
        nearest_[j] = o;
        pq.emplace(nd, j);
      }
    }
  }

  // GVD: neighbouring cells whose nearest obstacles are far apart lie on the ridge
  // between two obstacles (or two sides of one obstacle). Keep the cell nearer the ridge.
  for (int y = 0; y < h_; ++y) {
    for (int x = 0; x < w_; ++x) {
      const int i = idx(x, y);
      if (nearest_[i] < 0 || dist_[i] <= 0.0f || dist_[i] < p_.min_clearance ||
        !traversableIdx(i))
      {
        continue;
      }
      const int o = nearest_[i];
      const double thr = std::max(2.0, p_.separation_factor * dist_[i]);
      for (int k = 0; k < 4; ++k) {
        const int nx = x + kDx8[k], ny = y + kDy8[k];
        if (!inBounds(nx, ny)) {
          continue;
        }
        const int j = idx(nx, ny);
        const int oj = nearest_[j];
        if (oj < 0 || oj == o || dist_[j] <= 0.0f) {
          continue;
        }
        const double sx = (o % w_) - (oj % w_);
        const double sy = (o / w_) - (oj / w_);
        if (sx * sx + sy * sy > thr * thr && dist_[i] >= dist_[j]) {
          gvd_[i] = 1;
          break;
        }
      }
    }
  }
}

double GVDCore::stepCost(int i) const
{
  double c = gvd_[i] ? 1.0 : p_.off_gvd_penalty;
  if (p_.preferred_clearance > 0.0 && dist_[i] < p_.preferred_clearance) {
    c += p_.clearance_weight * (p_.preferred_clearance - dist_[i]) / p_.preferred_clearance;
  }
  if (cost_[i] >= p_.inscribed_cost && cost_[i] < p_.lethal_cost) {
    c += p_.inscribed_penalty;
  }
  return c;
}

bool GVDCore::plan(
  const Cell & start, const Cell & goal, std::vector<Cell> & path,
  const std::function<bool()> & cancelled) const
{
  used_fallback_ = false;
  if (p_.best_first) {
    if (planBestFirst(start, goal, path, cancelled)) {
      return true;
    }
    if (cancelled && cancelled()) {
      return false;
    }
    used_fallback_ = true;
  }
  return planAStar(start, goal, path, cancelled);
}

bool GVDCore::pathToGVD(const Cell & from, std::vector<Cell> & out) const
{
  // BFS (8-connected) over traversable cells to the nearest GVD cell. `from` itself may be
  // non-traversable (robot inside an inflated zone).
  out.clear();
  if (!inBounds(from.first, from.second)) {
    return false;
  }
  const int s = idx(from.first, from.second);
  std::vector<int> parent(w_ * h_, -2);
  std::deque<int> q;
  parent[s] = -1;
  q.push_back(s);
  int found = gvd_[s] ? s : -1;
  while (found < 0 && !q.empty()) {
    const int i = q.front();
    q.pop_front();
    const int x = i % w_, y = i / w_;
    for (int k = 0; k < 8 && found < 0; ++k) {
      const int nx = x + kDx8[k], ny = y + kDy8[k];
      if (!traversable(nx, ny) ||
        (k >= 4 && !traversable(nx, y) && !traversable(x, ny)))
      {
        continue;
      }
      const int j = idx(nx, ny);
      if (parent[j] != -2) {
        continue;
      }
      parent[j] = i;
      if (gvd_[j]) {
        found = j;
      }
      q.push_back(j);
    }
  }
  if (found < 0) {
    return false;
  }
  for (int i = found; i != -1; i = parent[i]) {
    out.emplace_back(i % w_, i / w_);
  }
  std::reverse(out.begin(), out.end());   // from ... GVD cell
  return true;
}

bool GVDCore::planBestFirst(
  const Cell & start, const Cell & goal, std::vector<Cell> & path,
  const std::function<bool()> & cancelled) const
{
  path.clear();
  if (!inBounds(start.first, start.second) || !traversable(goal.first, goal.second)) {
    return false;
  }
  std::vector<Cell> to_gvd, from_gvd;
  if (!pathToGVD(start, to_gvd) || !pathToGVD(goal, from_gvd)) {
    return false;
  }
  const int s = idx(to_gvd.back().first, to_gvd.back().second);
  const int t = idx(from_gvd.back().first, from_gvd.back().second);
  const int tx = t % w_, ty = t / w_;

  // Greedy best-first on GVD cells only: always expand the GVD cell closest to the target.
  const int n = w_ * h_;
  std::vector<int> parent(n, -2);
  std::vector<uint8_t> closed(n, 0);
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
  auto hdist = [&](int i) {
      const double d = dist_[i];
      return std::hypot(static_cast<double>(i % w_ - tx), static_cast<double>(i / w_ - ty)) -
             p_.clearance_bias * d +
             p_.edge_penalty * std::max(0.0, p_.preferred_clearance - d);
    };
  parent[s] = -1;
  open.emplace(hdist(s), s);
  int expansions = 0;
  bool reached = (s == t);
  while (!reached && !open.empty()) {
    const int i = open.top().second;
    open.pop();
    if (closed[i]) {
      continue;
    }
    closed[i] = 1;
    if (cancelled && (++expansions & 2047) == 0 && cancelled()) {
      return false;
    }
    const int x = i % w_, y = i / w_;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + kDx8[k], ny = y + kDy8[k];
      if (!inBounds(nx, ny)) {
        continue;
      }
      const int j = idx(nx, ny);
      if (!gvd_[j] || parent[j] != -2 || !traversableIdx(j)) {
        continue;
      }
      parent[j] = i;
      if (j == t) {
        reached = true;
        break;
      }
      open.emplace(hdist(j), j);
    }
  }
  if (!reached) {
    return false;   // GVD broken between start and goal
  }
  std::vector<Cell> along;
  for (int i = t; i != -1; i = parent[i]) {
    along.emplace_back(i % w_, i / w_);
  }
  std::reverse(along.begin(), along.end());

  // start -> GVD, along GVD, GVD -> goal (skip the duplicated junction cells)
  path = to_gvd;
  path.insert(path.end(), along.begin() + 1, along.end());
  for (auto it = from_gvd.rbegin() + 1; it != from_gvd.rend(); ++it) {
    path.push_back(*it);
  }
  return true;
}

bool GVDCore::planAStar(
  const Cell & start, const Cell & goal, std::vector<Cell> & path,
  const std::function<bool()> & cancelled) const
{
  path.clear();
  if (!inBounds(start.first, start.second) || !traversable(goal.first, goal.second)) {
    return false;
  }
  const int n = w_ * h_;
  const int s = idx(start.first, start.second);
  const int t = idx(goal.first, goal.second);
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> g(n, inf);
  std::vector<int> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);

  auto h = [&](int i) {
      return std::hypot(static_cast<double>(i % w_ - goal.first),
               static_cast<double>(i / w_ - goal.second));
    };
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
  g[s] = 0.0;
  open.emplace(h(s), s);
  int expansions = 0;

  while (!open.empty()) {
    const int i = open.top().second;
    open.pop();
    if (closed[i]) {
      continue;
    }
    closed[i] = 1;
    if (i == t) {
      break;
    }
    if (cancelled && (++expansions & 2047) == 0 && cancelled()) {
      return false;
    }
    const int x = i % w_, y = i / w_;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + kDx8[k], ny = y + kDy8[k];
      if (!traversable(nx, ny)) {
        continue;
      }
      const bool diagonal = k >= 4;
      if (diagonal && !traversable(nx, y) && !traversable(x, ny)) {
        continue;  // no squeezing between two diagonal obstacles
      }
      const int j = idx(nx, ny);
      if (closed[j]) {
        continue;
      }
      const double g2 = g[i] + (diagonal ? M_SQRT2 : 1.0) * stepCost(j);
      if (g2 < g[j]) {
        g[j] = g2;
        parent[j] = i;
        open.emplace(g2 + h(j), j);
      }
    }
  }
  if (g[t] == inf) {
    return false;
  }
  for (int i = t; i != -1; i = parent[i]) {
    path.emplace_back(i % w_, i / w_);
    if (i == s) {
      break;
    }
  }
  std::reverse(path.begin(), path.end());
  return true;
}

}  // namespace turtlebot3_gvd_planner
