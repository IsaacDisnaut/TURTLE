#include "turtlebot3_gvd_planner/gvd_planner.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace turtlebot3_gvd_planner
{

using nav2_util::declare_parameter_if_not_declared;

void GVDPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer>,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  logger_ = node->get_logger();
  name_ = name;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  auto p = [&](const std::string & key, const rclcpp::ParameterValue & v) {
      declare_parameter_if_not_declared(node, name_ + "." + key, v);
    };
  p("tolerance", rclcpp::ParameterValue(0.25));             // [m] goal snapping if goal is occupied
  p("allow_unknown", rclcpp::ParameterValue(false));
  p("unknown_is_obstacle", rclcpp::ParameterValue(true));
  p("min_clearance", rclcpp::ParameterValue(-1.0));         // [m] <0 = robot inscribed radius
  p("preferred_clearance", rclcpp::ParameterValue(0.3));    // [m]
  p("separation_factor", rclcpp::ParameterValue(1.0));
  p("off_gvd_penalty", rclcpp::ParameterValue(6.0));
  p("clearance_weight", rclcpp::ParameterValue(2.0));
  p("inscribed_penalty", rclcpp::ParameterValue(50.0));
  p("publish_gvd", rclcpp::ParameterValue(true));
  p("search", rclcpp::ParameterValue(std::string("best_first")));  // "best_first" | "astar"
  p("clearance_bias", rclcpp::ParameterValue(1.0));
  p("edge_penalty", rclcpp::ParameterValue(0.0));

  gvd_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
    name_ + "/gvd", rclcpp::QoS(1).transient_local().reliable());
  RCLCPP_INFO(logger_, "Configured GVD planner plugin %s", name_.c_str());
}

void GVDPlanner::cleanup() {gvd_pub_.reset();}
void GVDPlanner::activate() {gvd_pub_->on_activate();}
void GVDPlanner::deactivate() {gvd_pub_->on_deactivate();}

GVDParams GVDPlanner::readParams(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, double res)
{
  auto d = [&](const std::string & k) {return node->get_parameter(name_ + "." + k).as_double();};
  auto b = [&](const std::string & k) {return node->get_parameter(name_ + "." + k).as_bool();};
  GVDParams p;
  tolerance_ = d("tolerance");
  publish_gvd_ = b("publish_gvd");
  p.allow_unknown = b("allow_unknown");
  p.unknown_is_obstacle = b("unknown_is_obstacle");
  double min_clear = d("min_clearance");
  if (min_clear < 0.0) {
    min_clear = costmap_ros_->getLayeredCostmap()->getInscribedRadius();
  }
  p.min_clearance = min_clear / res;
  p.preferred_clearance = d("preferred_clearance") / res;
  p.separation_factor = d("separation_factor");
  p.off_gvd_penalty = d("off_gvd_penalty");
  p.clearance_weight = d("clearance_weight");
  p.inscribed_penalty = d("inscribed_penalty");
  const std::string search = node->get_parameter(name_ + ".search").as_string();
  if (search != "best_first" && search != "astar") {
    RCLCPP_WARN(logger_, "%s.search must be best_first or astar, got '%s' -> best_first",
      name_.c_str(), search.c_str());
  }
  p.best_first = (search != "astar");
  p.clearance_bias = d("clearance_bias");
  p.edge_penalty = d("edge_penalty");
  return p;
}

void GVDPlanner::publishGVD(double res, double ox, double oy)
{
  if (!publish_gvd_ || !gvd_pub_ || !gvd_pub_->is_activated()) {
    return;
  }
  auto node = node_.lock();
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = global_frame_;
  grid.header.stamp = node->now();
  grid.info.resolution = res;
  grid.info.width = core_.width();
  grid.info.height = core_.height();
  grid.info.origin.position.x = ox;
  grid.info.origin.position.y = oy;
  grid.info.origin.orientation.w = 1.0;
  grid.data.resize(core_.gvd().size());
  for (size_t i = 0; i < grid.data.size(); ++i) {
    grid.data[i] = core_.gvd()[i] ? 100 : (core_.distances()[i] <= 0.0f ? -1 : 0);
  }
  gvd_pub_->publish(grid);
}

nav_msgs::msg::Path GVDPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  auto node = node_.lock();
  unsigned int sx, sy, gx, gy;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
    throw nav2_core::StartOutsideMapBounds("GVD: start is outside the costmap");
  }
  if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
    throw nav2_core::GoalOutsideMapBounds("GVD: goal is outside the costmap");
  }

  int w, h;
  double res, ox, oy;
  std::vector<uint8_t> costs;
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    w = static_cast<int>(costmap_->getSizeInCellsX());
    h = static_cast<int>(costmap_->getSizeInCellsY());
    res = costmap_->getResolution();
    ox = costmap_->getOriginX();
    oy = costmap_->getOriginY();
    const unsigned char * m = costmap_->getCharMap();
    costs.assign(m, m + static_cast<size_t>(w) * h);
  }

  core_.compute(w, h, costs.data(), readParams(node, res));
  publishGVD(res, ox, oy);

  // Occupied goal: snap to the nearest traversable cell within tolerance.
  GVDCore::Cell goal_cell{static_cast<int>(gx), static_cast<int>(gy)};
  if (!core_.traversable(goal_cell.first, goal_cell.second)) {
    const int r = static_cast<int>(std::ceil(tolerance_ / res));
    double best = std::numeric_limits<double>::infinity();
    bool found = false;
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        const int x = static_cast<int>(gx) + dx, y = static_cast<int>(gy) + dy;
        const double dd = std::hypot(dx, dy);
        if (dd <= r && dd < best && core_.traversable(x, y)) {
          best = dd;
          goal_cell = {x, y};
          found = true;
        }
      }
    }
    if (!found) {
      throw nav2_core::GoalOccupied("GVD: goal is occupied and no free cell within tolerance");
    }
  }

  std::vector<GVDCore::Cell> cells;
  if (!core_.plan({static_cast<int>(sx), static_cast<int>(sy)}, goal_cell, cells, cancel_checker)) {
    if (cancel_checker && cancel_checker()) {
      throw nav2_core::PlannerCancelled("GVD: planning cancelled");
    }
    throw nav2_core::NoValidPathCouldBeFound("GVD: no path along the Voronoi diagram");
  }
  if (core_.usedFallback()) {
    RCLCPP_INFO(logger_, "GVD broken between start and goal: best-first failed, used A* fallback");
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node->now();
  const size_t n = cells.size();
  path.poses.reserve(n);
  for (size_t k = 0; k < n; ++k) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    if (k == 0) {
      ps.pose.position = start.pose.position;
    } else if (k + 1 == n) {
      ps.pose.position = goal.pose.position;
    } else {
      ps.pose.position.x = ox + (cells[k].first + 0.5) * res;
      ps.pose.position.y = oy + (cells[k].second + 0.5) * res;
    }
    path.poses.push_back(ps);
  }
  // Orientation along the path; last pose keeps the goal orientation.
  for (size_t k = 0; k + 1 < path.poses.size(); ++k) {
    const auto & a = path.poses[k].pose.position;
    const auto & b = path.poses[k + 1].pose.position;
    const double yaw = std::atan2(b.y - a.y, b.x - a.x);
    path.poses[k].pose.orientation.z = std::sin(yaw / 2.0);
    path.poses[k].pose.orientation.w = std::cos(yaw / 2.0);
  }
  if (!path.poses.empty()) {
    path.poses.back().pose.orientation = goal.pose.orientation;
  }
  return path;
}

}  // namespace turtlebot3_gvd_planner

PLUGINLIB_EXPORT_CLASS(turtlebot3_gvd_planner::GVDPlanner, nav2_core::GlobalPlanner)
