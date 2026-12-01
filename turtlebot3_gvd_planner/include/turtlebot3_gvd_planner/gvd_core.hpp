// Generalized Voronoi Diagram (GVD) planning core, independent of ROS.
//
// 1. Obstacle cells (costmap LETHAL, optionally UNKNOWN) are the Voronoi sites.
// 2. A brushfire (Dijkstra with nearest-obstacle propagation) gives every cell its
//    Euclidean distance to the nearest obstacle cell and which cell that is.
// 3. A free cell is on the GVD when a 4-neighbour's nearest obstacle lies on the
//    "other side": the two nearest obstacle cells are further apart than
//    separation_factor * clearance. Cells closer than min_clearance are dropped, so
//    the GVD only keeps lanes the robot fits through.
// 4. Search, one of:
//    - best-first (best_first = true): BFS from the start to the nearest GVD cell, greedy
//      best-first search moving ONLY on GVD cells. Priority =
//        straight-line distance to the target
//        - clearance_bias * clearance
//        + edge_penalty * max(0, preferred_clearance - clearance)
//      so a cell near an obstacle "looks further away" and wider GVD branches win. Moving ONLY on
//      to the GVD cell nearest the goal, then BFS from there to the goal.
//      Fast and always on the max-clearance ridge, but not guaranteed shortest. If the GVD
//      is broken between the two (no GVD-only route) it falls back to A*.
//    - A*: over the whole grid, GVD cells cost 1 per cell, off-GVD cells off_gvd_penalty,
//      plus a clearance and an inscribed-zone penalty.
#ifndef TURTLEBOT3_GVD_PLANNER__GVD_CORE_HPP_
#define TURTLEBOT3_GVD_PLANNER__GVD_CORE_HPP_

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

namespace turtlebot3_gvd_planner
{

struct GVDParams
{
  uint8_t lethal_cost{254};           // cells >= this (except unknown) are obstacles
  uint8_t inscribed_cost{253};
  uint8_t unknown_cost{255};
  bool unknown_is_obstacle{true};     // unknown cells act as Voronoi sites
  bool allow_unknown{false};          // path may cross unknown cells
  double min_clearance{2.0};          // [cells] GVD cells nearer than this to an obstacle are dropped
  double preferred_clearance{6.0};    // [cells] off-GVD cells nearer than this get clearance_weight
  double separation_factor{1.0};      // GVD test: nearest-obstacle separation > factor * clearance
  double off_gvd_penalty{6.0};        // cost multiplier for cells not on the GVD
  double clearance_weight{2.0};
  double inscribed_penalty{50.0};     // extra cost for inscribed (253) cells: only used near start/goal
  bool best_first{false};             // best-first along the GVD, A* fallback
  double clearance_bias{1.0};         // best-first priority = dist_to_target - bias * clearance
  double edge_penalty{3.0};           // best-first: + edge_penalty * (preferred_clearance - clearance)
                                      // for cells closer than preferred_clearance [cells]
};

class GVDCore
{
public:
  using Cell = std::pair<int, int>;

  // Build the distance field and the GVD for a costmap (row-major, width*height).
  void compute(int width, int height, const uint8_t * costs, const GVDParams & params);

  // Path from start to goal (both inclusive): best-first along the GVD (A* fallback) or A*,
  // per GVDParams::best_first. The start cell itself may be non-traversable (robot inside an
  // inflated zone). Returns false if no path or cancelled.
  bool plan(
    const Cell & start, const Cell & goal, std::vector<Cell> & path,
    const std::function<bool()> & cancelled = nullptr) const;

  // True if the last plan() used best-first but had to fall back to A*.
  bool usedFallback() const {return used_fallback_;}

  bool traversable(int x, int y) const;
  bool inBounds(int x, int y) const {return x >= 0 && y >= 0 && x < w_ && y < h_;}
  float distance(int x, int y) const {return dist_[idx(x, y)];}
  bool onGVD(int x, int y) const {return gvd_[idx(x, y)] != 0;}
  int width() const {return w_;}
  int height() const {return h_;}
  const std::vector<uint8_t> & gvd() const {return gvd_;}
  const std::vector<float> & distances() const {return dist_;}

private:
  int idx(int x, int y) const {return y * w_ + x;}
  bool isSite(int i) const;
  bool traversableIdx(int i) const;
  double stepCost(int i) const;
  bool planAStar(
    const Cell & start, const Cell & goal, std::vector<Cell> & path,
    const std::function<bool()> & cancelled) const;
  bool planBestFirst(
    const Cell & start, const Cell & goal, std::vector<Cell> & path,
    const std::function<bool()> & cancelled) const;
  bool pathToGVD(const Cell & from, std::vector<Cell> & out) const;

  int w_{0};
  int h_{0};
  GVDParams p_;
  std::vector<uint8_t> cost_;
  std::vector<float> dist_;
  std::vector<int> nearest_;
  std::vector<uint8_t> gvd_;
  mutable bool used_fallback_{false};
};

}  // namespace turtlebot3_gvd_planner

#endif  // TURTLEBOT3_GVD_PLANNER__GVD_CORE_HPP_
