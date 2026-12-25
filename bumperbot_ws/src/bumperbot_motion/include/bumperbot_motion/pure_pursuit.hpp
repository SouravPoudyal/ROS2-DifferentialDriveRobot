#ifndef BUMPERBOT_MOTION__PURE_PURSUIT_HPP_
#define BUMPERBOT_MOTION__PURE_PURSUIT_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"

namespace bumperbot_motion
{

class PurePursuit : public nav2_core::Controller
{
public:
  PurePursuit() = default;
  ~PurePursuit() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  geometry_msgs::msg::PoseStamped getCarrotPose(
    const nav_msgs::msg::Path & transformed_plan) const;
  double getCurvature(const geometry_msgs::msg::Pose & carrot_pose) const;

  nav2_util::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::string plugin_name_;
  std::string base_frame_;

  nav_msgs::msg::Path global_plan_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr carrot_pub_;

  double look_ahead_distance_{0.5};
  double max_linear_velocity_{0.3};
  double base_max_linear_velocity_{0.3};
  double min_linear_velocity_{0.1};
  double max_angular_velocity_{1.0};
  double regulated_curvature_threshold_{1.0};
  double rotate_to_heading_angle_{0.70};
  double transform_tolerance_{0.5};
  bool is_rotating_{false};
};

}  // namespace bumperbot_motion

#endif  // BUMPERBOT_MOTION__PURE_PURSUIT_HPP_