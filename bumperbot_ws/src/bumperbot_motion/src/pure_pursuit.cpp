#include "bumperbot_motion/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"

namespace bumperbot_motion
{

void PurePursuit::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  base_frame_ = costmap_ros_->getBaseFrameID();

  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".look_ahead_distance", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".max_linear_velocity", rclcpp::ParameterValue(0.3));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".min_linear_velocity", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".max_angular_velocity", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".regulated_curvature_threshold", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".rotate_to_heading_angle", rclcpp::ParameterValue(0.70));
  nav2_util::declare_parameter_if_not_declared(
    node_, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.5));

  node_->get_parameter(plugin_name_ + ".look_ahead_distance", look_ahead_distance_);
  node_->get_parameter(plugin_name_ + ".max_linear_velocity", max_linear_velocity_);
  node_->get_parameter(plugin_name_ + ".min_linear_velocity", min_linear_velocity_);
  node_->get_parameter(plugin_name_ + ".max_angular_velocity", max_angular_velocity_);
  node_->get_parameter(
    plugin_name_ + ".regulated_curvature_threshold", regulated_curvature_threshold_);
  node_->get_parameter(plugin_name_ + ".rotate_to_heading_angle", rotate_to_heading_angle_);
  node_->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance_);

  base_max_linear_velocity_ = max_linear_velocity_;

  carrot_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/pure_pursuit/carrot", 10);

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured PurePursuit '%s' (look_ahead=%.2fm, v_max=%.2fm/s, w_max=%.2frad/s)",
    plugin_name_.c_str(), look_ahead_distance_, max_linear_velocity_, max_angular_velocity_);
}

void PurePursuit::cleanup()
{
  RCLCPP_INFO(node_->get_logger(), "Cleaning up PurePursuit '%s'", plugin_name_.c_str());
  carrot_pub_.reset();
}

void PurePursuit::activate()
{
  RCLCPP_INFO(node_->get_logger(), "Activating PurePursuit '%s'", plugin_name_.c_str());
  carrot_pub_->on_activate();
}

void PurePursuit::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "Deactivating PurePursuit '%s'", plugin_name_.c_str());
  carrot_pub_->on_deactivate();
}

void PurePursuit::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  is_rotating_ = false;
}

void PurePursuit::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    max_linear_velocity_ = base_max_linear_velocity_;
  } else if (percentage) {
    max_linear_velocity_ = base_max_linear_velocity_ * speed_limit / 100.0;
  } else {
    max_linear_velocity_ = std::min(base_max_linear_velocity_, speed_limit);
  }
}

geometry_msgs::msg::TwistStamped PurePursuit::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = base_frame_;
  cmd_vel.header.stamp = pose.header.stamp;

  if (global_plan_.poses.empty()) {
    throw nav2_core::PlannerException("PurePursuit received an empty plan.");
  }

  // Transform the entire plan into base_footprint in one TF lookup
  const std::string plan_frame =
    global_plan_.header.frame_id.empty() ? "map" : global_plan_.header.frame_id;
  geometry_msgs::msg::TransformStamped plan_to_base;
  try {
    plan_to_base = tf_->lookupTransform(
      base_frame_, plan_frame, tf2::TimePointZero,
      tf2::durationFromSec(transform_tolerance_));
  } catch (const tf2::TransformException & ex) {
    throw nav2_core::PlannerException(
      std::string("PurePursuit TF error (") + plan_frame + " -> " + base_frame_ + "): " + ex.what());
  }

  nav_msgs::msg::Path plan_in_base;
  plan_in_base.header.frame_id = base_frame_;
  plan_in_base.header.stamp = pose.header.stamp;
  plan_in_base.poses.reserve(global_plan_.poses.size());

  for (const auto & p : global_plan_.poses) {
    geometry_msgs::msg::PoseStamped transformed_pose;
    tf2::doTransform(p, transformed_pose, plan_to_base);
    transformed_pose.header = plan_in_base.header;
    plan_in_base.poses.push_back(transformed_pose);
  }

  // Select look-ahead carrot point in base_footprint and publish for RViz2
  geometry_msgs::msg::PoseStamped carrot_pose = getCarrotPose(plan_in_base);
  carrot_pub_->publish(carrot_pose);

  const auto & goal_in_base = plan_in_base.poses.back().pose.position;
  const double goal_distance = std::hypot(goal_in_base.x, goal_in_base.y);
  const double heading_error = std::atan2(carrot_pose.pose.position.y, carrot_pose.pose.position.x);

  // Rotate in place with hysteresis (enter > rotate_to_heading_angle_, exit < 0.25 rad)
  if (std::abs(heading_error) > rotate_to_heading_angle_) {
    is_rotating_ = true;
  } else if (std::abs(heading_error) < 0.25) {
    is_rotating_ = false;
  }

  if (is_rotating_) {
    cmd_vel.twist.linear.x = 0.0;
    cmd_vel.twist.angular.z = std::copysign(
      std::min(max_angular_velocity_, std::max(0.90, std::abs(heading_error))),
      heading_error);
  } else {
    const double curvature = getCurvature(carrot_pose.pose);
    double v = max_linear_velocity_;

    // Regulated Pure Pursuit: slow down proportionally on tight curves
    if (std::abs(curvature) > regulated_curvature_threshold_) {
      v = std::max(
        min_linear_velocity_,
        v * (regulated_curvature_threshold_ / std::abs(curvature)));
    }

    // Gentle approach slowdown near the final goal
    if (goal_distance < look_ahead_distance_) {
      v = std::max(
        min_linear_velocity_,
        v * (goal_distance / look_ahead_distance_));
    }

    double w = v * curvature;
    w = std::clamp(w, -max_angular_velocity_, max_angular_velocity_);

    cmd_vel.twist.linear.x = v;
    cmd_vel.twist.angular.z = w;
  }

  return cmd_vel;
}

geometry_msgs::msg::PoseStamped PurePursuit::getCarrotPose(
  const nav_msgs::msg::Path & transformed_plan) const
{
  geometry_msgs::msg::PoseStamped carrot = transformed_plan.poses.back();
  for (auto it = transformed_plan.poses.rbegin(); it != transformed_plan.poses.rend(); ++it) {
    const double dist = std::hypot(it->pose.position.x, it->pose.position.y);
    if (dist > look_ahead_distance_) {
      carrot = *it;
    } else {
      break;
    }
  }
  return carrot;
}

double PurePursuit::getCurvature(const geometry_msgs::msg::Pose & carrot_pose) const
{
  const double dist_sq =
    carrot_pose.position.x * carrot_pose.position.x +
    carrot_pose.position.y * carrot_pose.position.y;
  if (dist_sq > 0.001) {
    return 2.0 * carrot_pose.position.y / dist_sq;
  }
  return 0.0;
}

}  // namespace bumperbot_motion

PLUGINLIB_EXPORT_CLASS(bumperbot_motion::PurePursuit, nav2_core::Controller)