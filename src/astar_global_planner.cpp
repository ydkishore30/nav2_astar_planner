#include <memory>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "nav2_astar_planner/astar.hpp"

namespace nav2_astar_planner
{

class AStarGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> /*tf*/,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    name_ = name;
    costmap_ = costmap_ros->getCostmap();
    global_frame_ = costmap_ros->getGlobalFrameID();
    RCLCPP_INFO(logger_, "[%s] AStarGlobalPlanner configured", name_.c_str());
  }

  void cleanup() override    { RCLCPP_INFO(logger_, "[%s] cleanup", name_.c_str()); }
  void activate() override   { RCLCPP_INFO(logger_, "[%s] activate", name_.c_str()); }
  void deactivate() override { RCLCPP_INFO(logger_, "[%s] deactivate", name_.c_str()); }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> /*cancel_checker*/) override
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = clock_->now();

    const int W = static_cast<int>(costmap_->getSizeInCellsX());
    const int H = static_cast<int>(costmap_->getSizeInCellsY());

    unsigned int sx, sy, gx, gy;
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
      RCLCPP_WARN(logger_, "[%s] Start outside map", name_.c_str());
      return path;
    }
    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
      RCLCPP_WARN(logger_, "[%s] Goal outside map", name_.c_str());
      return path;
    }

    std::vector<int> grid(W * H, 0);
    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        unsigned char cost = costmap_->getCost(x, y);
        grid[y * W + x] = (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) ? 1 : 0;
      }
    }

    const int start_idx = sy * W + sx;
    const int goal_idx  = gy * W + gx;

    auto cells = astar(grid, W, H, start_idx, goal_idx);

    if (cells.empty()) {
      RCLCPP_WARN(logger_, "[%s] No path found", name_.c_str());
      return path;
    }

    for (int idx : cells) {
      const unsigned int mx = idx % W;
      const unsigned int my = idx / W;
      double wx, wy;
      costmap_->mapToWorld(mx, my, wx, wy);
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      p.pose.position.x = wx;
      p.pose.position.y = wy;
      p.pose.orientation.w = 1.0;
      path.poses.push_back(p);
    }
    RCLCPP_INFO(logger_, "[%s] path with %zu poses", name_.c_str(), path.poses.size());
    return path;
  }

private:
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("AStarGlobalPlanner")};
  rclcpp::Clock::SharedPtr clock_;
  std::string name_;
  std::string global_frame_;
};

}  // namespace nav2_astar_planner

PLUGINLIB_EXPORT_CLASS(nav2_astar_planner::AStarGlobalPlanner, nav2_core::GlobalPlanner)
