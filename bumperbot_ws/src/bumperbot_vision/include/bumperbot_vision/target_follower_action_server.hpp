#ifndef BUMPERBOT_VISION__TARGET_FOLLOWER_ACTION_SERVER_HPP_
#define BUMPERBOT_VISION__TARGET_FOLLOWER_ACTION_SERVER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "bumperbot_msgs/action/follow_target.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace bumperbot_vision
{

class TargetFollowerActionServer : public rclcpp::Node
{
public:
  using FollowTarget = bumperbot_msgs::action::FollowTarget;
  using GoalHandleFollowTarget = rclcpp_action::ServerGoalHandle<FollowTarget>;

  explicit TargetFollowerActionServer(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~TargetFollowerActionServer() override;

private:
  void resetTrackingStateLocked();
  void stopRobot();
  std::optional<geometry_msgs::msg::PointStamped> lookupPoint(
    const geometry_msgs::msg::PointStamped & pt_in,
    const std::string & target_frame);

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowTarget::Goal> goal);

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleFollowTarget> goal_handle);

  void handleAccepted(const std::shared_ptr<GoalHandleFollowTarget> goal_handle);

  void cb2D(const vision_msgs::msg::Detection2DArray::SharedPtr msg);
  void cb3D(const vision_msgs::msg::Detection3DArray::SharedPtr msg);
  void cbScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  void execute(const std::shared_ptr<GoalHandleFollowTarget> goal_handle);

  // Control and tracking parameters
  double cx_{322.8};
  double pixel_deadband_{25.0};
  double dist_deadband_{0.12};
  double kp_ang_{0.0025};
  double kd_ang_{0.00015};
  double min_ang_{0.45};
  double max_ang_{0.80};
  double kp_lin_{0.45};
  double min_lin_{0.08};
  double max_lin_{0.20};
  bool allow_reverse_{false};
  double ema_alpha_{0.35};
  double lost_timeout_{2.5};
  double relock_radius_{0.65};
  double relock_window_{10.0};
  double relock_delay_{0.8};
  std::string base_frame_{"base_footprint"};
  std::string map_frame_{"map"};

  // LiDAR front-corridor obstacle guard parameters
  std::string scan_topic_{"/scan"};
  double obstacle_stop_dist_{0.55};
  double obstacle_slow_dist_{0.90};
  double front_corridor_half_width_{0.20};

  // ROS 2 interfaces
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr sub_2d_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_3d_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp_action::Server<FollowTarget>::SharedPtr action_server_;

  // Threading and shared state
  std::atomic<bool> goal_active_{false};
  std::thread worker_thread_;
  std::mutex state_mutex_;

  std::string target_class_{"chair"};
  std::string active_id_;
  bool pinned_id_{false};
  double standoff_dist_{1.5};

  bool has_last_2d_{false};
  double last_u_{0.0};
  double last_2d_time_{0.0};
  double du_filt_{0.0};

  bool has_last_3d_{false};
  double last_dist_{0.0};
  double last_3d_time_{0.0};

  bool has_map_anchor_{false};
  std::pair<double, double> map_anchor_{0.0, 0.0};
  double map_anchor_time_{0.0};

  // Scan guard state
  bool has_scan_{false};
  double min_front_dist_{999.0};
  double last_scan_time_{0.0};
  bool obstacle_blocked_{false};
};

}  // namespace bumperbot_vision

#endif  // BUMPERBOT_VISION__TARGET_FOLLOWER_ACTION_SERVER_HPP_