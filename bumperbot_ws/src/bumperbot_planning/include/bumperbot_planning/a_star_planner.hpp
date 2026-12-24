#ifndef BUMPERBOT_PLANNING__A_STAR_PLANNER_HPP_
#define BUMPERBOT_PLANNING__A_STAR_PLANNER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_msgs/action/smooth_path.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"

namespace bumperbot_planning
{

struct AStarNode
{
  int x;
  int y;
  double cost;
  double heuristic;

  // Min-heap comparator with tie-breaking toward lower heuristic (closer to goal)
  bool operator>(const AStarNode & other) const
  {
    const double f_self = cost + heuristic;
    const double f_other = other.cost + other.heuristic;
    if (f_self == f_other) {
      return heuristic > other.heuristic;
    }
    return f_self > f_other;
  }
};

class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
  AStarPlanner() = default;
  ~AStarPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  bool isCellFree(unsigned int mx, unsigned int my) const;
  double computeHeuristic(int x1, int y1, int x2, int y2) const;

  nav2_util::LifecycleNode::SharedPtr node_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Node::SharedPtr smooth_node_;
  rclcpp_action::Client<nav2_msgs::action::SmoothPath>::SharedPtr smooth_client_;
  std::string smoother_id_{"simple_smoother"};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string global_frame_;
  std::string name_;

  bool allow_diagonal_{true};
  bool allow_unknown_{false};
  int lethal_cost_{253};     // nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE
  double cost_weight_{0.08}; // Scaled for 0..252 costmap range
  bool check_for_collisions_{true};
};

}  // namespace bumperbot_planning

#endif  // BUMPERBOT_PLANNING__A_STAR_PLANNER_HPP_