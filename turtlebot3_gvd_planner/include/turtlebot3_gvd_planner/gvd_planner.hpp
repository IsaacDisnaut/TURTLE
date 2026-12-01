// Nav2 global planner plugin wrapping GVDCore.
#ifndef TURTLEBOT3_GVD_PLANNER__GVD_PLANNER_HPP_
#define TURTLEBOT3_GVD_PLANNER__GVD_PLANNER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"
#include "turtlebot3_gvd_planner/gvd_core.hpp"

namespace turtlebot3_gvd_planner
{

class GVDPlanner : public nav2_core::GlobalPlanner
{
public:
  GVDPlanner() = default;
  ~GVDPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  GVDParams readParams(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, double resolution);
  void publishGVD(double resolution, double origin_x, double origin_y);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::string global_frame_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("GVDPlanner")};
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr gvd_pub_;
  GVDCore core_;
  double tolerance_{0.25};
  bool publish_gvd_{true};
};

}  // namespace turtlebot3_gvd_planner

#endif  // TURTLEBOT3_GVD_PLANNER__GVD_PLANNER_HPP_
