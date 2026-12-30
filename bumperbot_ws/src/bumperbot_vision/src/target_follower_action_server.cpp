#include "bumperbot_vision/target_follower_action_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace bumperbot_vision
{

namespace
{
template<typename DetectionT>
std::string extractClass(const DetectionT & det)
{
  if (det.results.empty()) {
    return "";
  }
  return det.results[0].hypothesis.class_id;
}
}  // namespace

TargetFollowerActionServer::TargetFollowerActionServer(const rclcpp::NodeOptions & options)
: Node("target_follower_action_server", options)
{
  const bool is_sim = this->has_parameter("use_sim_time") && this->get_parameter("use_sim_time").as_bool();
  cx_ = declare_parameter<double>("cx", 322.8);
  pixel_deadband_ = declare_parameter<double>("pixel_deadband", 25.0);
  dist_deadband_ = declare_parameter<double>("dist_deadband", 0.12);
  kp_ang_ = declare_parameter<double>("kp_ang", is_sim ? 0.0012 : 0.0025);
  kd_ang_ = declare_parameter<double>("kd_ang", 0.00015);
  min_ang_ = declare_parameter<double>("min_ang", is_sim ? 0.0 : 0.45);
  max_ang_ = declare_parameter<double>("max_ang", is_sim ? 0.45 : 0.80);
  kp_lin_ = declare_parameter<double>("kp_lin", 0.45);
  min_lin_ = declare_parameter<double>("min_lin", is_sim ? 0.0 : 0.08);
  max_lin_ = declare_parameter<double>("max_lin", 0.20);
  allow_reverse_ = declare_parameter<bool>("allow_reverse", false);
  ema_alpha_ = declare_parameter<double>("ema_alpha", 0.35);
  lost_timeout_ = declare_parameter<double>("lost_timeout", 2.5);
  relock_radius_ = declare_parameter<double>("relock_radius", 0.65);
  relock_window_ = declare_parameter<double>("relock_window", 10.0);
  relock_delay_ = declare_parameter<double>("relock_delay", 0.8);
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  map_frame_ = declare_parameter<std::string>("map_frame", "map");

  scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
  obstacle_stop_dist_ = declare_parameter<double>("obstacle_stop_dist", 0.55);
  obstacle_slow_dist_ = declare_parameter<double>("obstacle_slow_dist", 0.90);
  front_corridor_half_width_ = declare_parameter<double>("front_corridor_half_width", 0.20);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Silent on /cmd_vel unless an action goal is actively executing
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  sub_2d_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    "/vision/detections_2d", 10,
    std::bind(&TargetFollowerActionServer::cb2D, this, std::placeholders::_1));

  sub_3d_ = create_subscription<vision_msgs::msg::Detection3DArray>(
    "/vision/detections_3d", 10,
    std::bind(&TargetFollowerActionServer::cb3D, this, std::placeholders::_1));

  sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&TargetFollowerActionServer::cbScan, this, std::placeholders::_1));

  using namespace std::placeholders;
  action_server_ = rclcpp_action::create_server<FollowTarget>(
    this,
    "follow_target",
    std::bind(&TargetFollowerActionServer::handleGoal, this, _1, _2),
    std::bind(&TargetFollowerActionServer::handleCancel, this, _1),
    std::bind(&TargetFollowerActionServer::handleAccepted, this, _1));

  RCLCPP_INFO(
    get_logger(),
    "C++ FollowTarget Action Server ready on /follow_target "
    "(sim=%s, min_ang=%.2f, min_lin=%.2f, scan_guard: stop=%.2fm, slow=%.2fm, half_width=%.2fm)",
    is_sim ? "true" : "false", min_ang_, min_lin_,
    obstacle_stop_dist_, obstacle_slow_dist_, front_corridor_half_width_);
}

TargetFollowerActionServer::~TargetFollowerActionServer()
{
  goal_active_.store(false);
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  stopRobot();
}

void TargetFollowerActionServer::resetTrackingStateLocked()
{
  target_class_ = "chair";
  active_id_.clear();
  pinned_id_ = false;
  standoff_dist_ = 1.5;

  has_last_2d_ = false;
  last_u_ = 0.0;
  last_2d_time_ = 0.0;
  du_filt_ = 0.0;

  has_last_3d_ = false;
  last_dist_ = 0.0;
  last_3d_time_ = 0.0;

  has_map_anchor_ = false;
  map_anchor_ = {0.0, 0.0};
  map_anchor_time_ = 0.0;

  has_scan_ = false;
  min_front_dist_ = 999.0;
  last_scan_time_ = 0.0;
  obstacle_blocked_ = false;
}

void TargetFollowerActionServer::stopRobot()
{
  if (rclcpp::ok() && cmd_pub_) {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }
}

std::optional<geometry_msgs::msg::PointStamped> TargetFollowerActionServer::lookupPoint(
  const geometry_msgs::msg::PointStamped & pt_in,
  const std::string & target_frame)
{
  try {
    auto tf = tf_buffer_->lookupTransform(
      target_frame,
      pt_in.header.frame_id,
      tf2::TimePointZero,
      tf2::durationFromSec(0.1));
    geometry_msgs::msg::PointStamped pt_out;
    tf2::doTransform(pt_in, pt_out, tf);
    return pt_out;
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

rclcpp_action::GoalResponse TargetFollowerActionServer::handleGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const FollowTarget::Goal> goal)
{
  if (goal_active_.load()) {
    RCLCPP_WARN(get_logger(), "Rejecting FollowTarget goal: another goal is active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  RCLCPP_INFO(
    get_logger(),
    "Accepting FollowTarget: class='%s', standoff=%.2fm, timeout=%.1fs",
    goal->target_class.c_str(), goal->standoff_dist, goal->timeout);
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TargetFollowerActionServer::handleCancel(
  const std::shared_ptr<GoalHandleFollowTarget>)
{
  RCLCPP_INFO(get_logger(), "FollowTarget cancel requested — stopping robot");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void TargetFollowerActionServer::handleAccepted(
  const std::shared_ptr<GoalHandleFollowTarget> goal_handle)
{
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  goal_active_.store(true);
  worker_thread_ = std::thread(
    &TargetFollowerActionServer::execute, this, goal_handle);
}

void TargetFollowerActionServer::cb2D(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
  if (!goal_active_.load()) {
    return;
  }

  const double now = this->now().seconds();
  std::lock_guard<std::mutex> lock(state_mutex_);

  const vision_msgs::msg::Detection2D * best_auto = nullptr;
  double best_area = -1.0;
  const vision_msgs::msg::Detection2D * match = nullptr;

  for (const auto & det : msg->detections) {
    if (extractClass(det) != target_class_) {
      continue;
    }
    if (active_id_.empty()) {
      const double area = det.bbox.size_x * det.bbox.size_y;
      if (!det.id.empty() && area > best_area) {
        best_area = area;
        best_auto = &det;
      }
    } else if (det.id == active_id_) {
      match = &det;
      break;
    }
  }

  if (active_id_.empty() && best_auto != nullptr) {
    active_id_ = best_auto->id;
    match = best_auto;
    RCLCPP_INFO(
      get_logger(), "Auto-locked %s ID:%s", target_class_.c_str(), active_id_.c_str());
  }

  if (match == nullptr) {
    return;
  }

  const double u = match->bbox.center.position.x;
  if (has_last_2d_) {
    const double dt = now - last_2d_time_;
    if (dt > 0.02 && dt < 0.5) {
      const double du_raw = (u - last_u_) / dt;
      du_filt_ = ema_alpha_ * du_raw + (1.0 - ema_alpha_) * du_filt_;
    }
  }
  last_u_ = u;
  last_2d_time_ = now;
  has_last_2d_ = true;
}

void TargetFollowerActionServer::cb3D(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
{
  if (!goal_active_.load()) {
    return;
  }

  const double now = this->now().seconds();
  std::lock_guard<std::mutex> lock(state_mutex_);

  const vision_msgs::msg::Detection3D * match = nullptr;
  for (const auto & det : msg->detections) {
    if (extractClass(det) == target_class_ && !active_id_.empty() && det.id == active_id_) {
      match = &det;
      break;
    }
  }

  // Ego-motion-invariant 3D map-frame re-locking if ByteTrack ID reset
  if (match == nullptr && has_map_anchor_) {
    const double age_2d = has_last_2d_ ? (now - last_2d_time_) : 999.0;
    const double anchor_age = now - map_anchor_time_;

    if (age_2d > relock_delay_ && anchor_age <= relock_window_) {
      const vision_msgs::msg::Detection3D * best_det = nullptr;
      double best_err = relock_radius_;

      for (const auto & det : msg->detections) {
        if (extractClass(det) != target_class_ || det.id.empty()) {
          continue;
        }
        geometry_msgs::msg::PointStamped pt;
        pt.header = msg->header;
        pt.point = det.bbox.center.position;
        auto pt_map = lookupPoint(pt, map_frame_);
        if (!pt_map.has_value()) {
          continue;
        }
        const double err = std::hypot(
          pt_map->point.x - map_anchor_.first,
          pt_map->point.y - map_anchor_.second);
        if (err < best_err) {
          best_err = err;
          best_det = &det;
        }
      }

      if (best_det != nullptr) {
        const std::string old_id = active_id_;
        active_id_ = best_det->id;
        du_filt_ = 0.0;  // prevent derivative kick on ID handoff
        match = best_det;
        RCLCPP_INFO(
          get_logger(), "3D map re-lock: ID:%s -> ID:%s (%.2fm)",
          old_id.c_str(), active_id_.c_str(), best_err);
      }
    } else if (anchor_age > relock_window_) {
      has_map_anchor_ = false;
      if (!pinned_id_) {
        active_id_.clear();
      }
    }
  }

  if (match == nullptr) {
    return;
  }

  geometry_msgs::msg::PointStamped pt;
  pt.header = msg->header;
  pt.point = match->bbox.center.position;

  if (auto pt_base = lookupPoint(pt, base_frame_); pt_base.has_value()) {
    last_dist_ = std::hypot(pt_base->point.x, pt_base->point.y);
    last_3d_time_ = now;
    has_last_3d_ = true;
  }

  if (auto pt_map = lookupPoint(pt, map_frame_); pt_map.has_value()) {
    map_anchor_ = {pt_map->point.x, pt_map->point.y};
    map_anchor_time_ = now;
    has_map_anchor_ = true;
  }
}

void TargetFollowerActionServer::cbScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!goal_active_.load()) {
    return;
  }

  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(
      base_frame_, msg->header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.05));
  } catch (const tf2::TransformException &) {
    return;
  }

  const double tx = tf.transform.translation.x;
  const double ty = tf.transform.translation.y;
  const auto & q = tf.transform.rotation;
  const double r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double r01 = 2.0 * (q.x * q.y - q.z * q.w);
  const double r10 = 2.0 * (q.x * q.y + q.z * q.w);
  const double r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);

  const double r_min = std::max(static_cast<double>(msg->range_min), 0.20);
  const double r_max = static_cast<double>(msg->range_max);
  double min_dist = 999.0;

  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const double r = static_cast<double>(msg->ranges[i]);
    if (!std::isfinite(r) || r < r_min || r > r_max) {
      continue;
    }
    const double angle =
      static_cast<double>(msg->angle_min) + static_cast<double>(i) * msg->angle_increment;
    const double lx = r * std::cos(angle);
    const double ly = r * std::sin(angle);

    const double bx = tx + r00 * lx + r01 * ly;
    const double by = ty + r10 * lx + r11 * ly;

    if (bx > 0.05 && std::abs(by) <= front_corridor_half_width_) {
      min_dist = std::min(min_dist, std::hypot(bx, by));
    }
  }

  const double now = this->now().seconds();
  std::lock_guard<std::mutex> lock(state_mutex_);
  min_front_dist_ = min_dist;
  last_scan_time_ = now;
  has_scan_ = true;
}

void TargetFollowerActionServer::execute(
  const std::shared_ptr<GoalHandleFollowTarget> goal_handle)
{
  const auto req = goal_handle->get_goal();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    resetTrackingStateLocked();
    target_class_ = req->target_class.empty() ? "chair" : req->target_class;
    active_id_ = req->target_id;
    pinned_id_ = !active_id_.empty();
    standoff_dist_ = (req->standoff_dist > 0.0f) ? static_cast<double>(req->standoff_dist) : 1.5;
  }

  const double timeout = static_cast<double>(req->timeout);
  const double hold_duration = static_cast<double>(req->hold_duration);

  double last_seen_any = this->now().seconds();
  double last_fb_time = 0.0;
  bool settled = false;
  double settled_since = 0.0;

  auto feedback = std::make_shared<FollowTarget::Feedback>();
  auto result = std::make_shared<FollowTarget::Result>();

  while (rclcpp::ok() && goal_active_.load()) {
    if (goal_handle->is_canceling()) {
      stopRobot();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        result->final_target_id = active_id_;
      }
      result->success = true;
      result->message = "Canceled by Behavior Tree";
      goal_handle->canceled(result);
      goal_active_.store(false);
      return;
    }

    const double now = this->now().seconds();
    geometry_msgs::msg::Twist cmd;
    bool has_2d = false;
    double e_u = 0.0;
    double dist = -1.0;
    std::string active_id_copy;
    std::string target_class_copy;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      has_2d = has_last_2d_ && ((now - last_2d_time_) <= lost_timeout_);
      const bool has_3d = has_last_3d_ && ((now - last_3d_time_) <= lost_timeout_);

      active_id_copy = active_id_;
      target_class_copy = target_class_;

      if (has_2d) {
        last_seen_any = now;
        e_u = cx_ - last_u_;

        if (std::abs(e_u) >= pixel_deadband_) {
          const double w = kp_ang_ * e_u - kd_ang_ * du_filt_;
          double w_cmd = std::clamp(w, -max_ang_, max_ang_);
          if (std::abs(w_cmd) > 1e-3 && std::abs(w_cmd) < min_ang_) {
            w_cmd = std::copysign(min_ang_, w_cmd);
          }
          cmd.angular.z = w_cmd;
        }

        if (has_3d) {
          dist = last_dist_;
          const double e_d = dist - standoff_dist_;
          const double turn_scale = std::max(0.0, 1.0 - std::abs(e_u) / 240.0);

          if (std::abs(e_d) >= dist_deadband_) {
            const double v_min = allow_reverse_ ? -0.12 : 0.0;
            const double v = kp_lin_ * e_d * turn_scale;
            cmd.linear.x = std::clamp(v, v_min, max_lin_);
          }

          // Optional settle-and-succeed mode
          if (hold_duration > 0.0) {
            if (std::abs(e_u) < pixel_deadband_ * 1.5 &&
              std::abs(e_d) < dist_deadband_ * 1.25)
            {
              if (!settled) {
                settled = true;
                settled_since = now;
              } else if ((now - settled_since) >= hold_duration) {
                stopRobot();
                result->success = true;
                result->message = "Held standoff distance";
                result->final_target_id = active_id_copy;
                goal_handle->succeed(result);
                goal_active_.store(false);
                return;
              }
            } else {
              settled = false;
            }
          }
        }
      } else {
        settled = false;
      }

      // TF-aware LiDAR front-corridor obstacle guard (blocks forward motion only)
      const bool has_fresh_scan = has_scan_ && ((now - last_scan_time_) <= 1.0);
      if (cmd.linear.x > 0.0) {
        if (!has_fresh_scan) {
          cmd.linear.x = 0.0;
        } else if (min_front_dist_ <= obstacle_stop_dist_) {
          cmd.linear.x = 0.0;
          if (!obstacle_blocked_) {
            obstacle_blocked_ = true;
            RCLCPP_WARN(
              get_logger(),
              "Obstacle guard: front clearance %.2fm <= %.2fm — halting forward motion",
              min_front_dist_, obstacle_stop_dist_);
          }
        } else {
          obstacle_blocked_ = false;
          if (min_front_dist_ < obstacle_slow_dist_) {
            const double scale =
              (min_front_dist_ - obstacle_stop_dist_) /
              std::max(0.05, obstacle_slow_dist_ - obstacle_stop_dist_);
            cmd.linear.x *= std::clamp(scale, 0.0, 1.0);
          }
        }
      } else if (has_fresh_scan && min_front_dist_ > obstacle_stop_dist_) {
        obstacle_blocked_ = false;
      }
      if (cmd.linear.x > 1e-3 && cmd.linear.x < min_lin_) {
        cmd.linear.x = min_lin_;
      }
    }

    cmd_pub_->publish(cmd);

    // Publish feedback at ~5 Hz
    if ((now - last_fb_time) >= 0.2) {
      feedback->active_target_id = active_id_copy;
      feedback->current_distance = static_cast<float>(dist);
      feedback->pixel_error = static_cast<float>(e_u);
      feedback->target_visible = has_2d;
      goal_handle->publish_feedback(feedback);
      last_fb_time = now;
    }

    // Timeout if target never appears or stays lost too long
    if (timeout > 0.0 && (now - last_seen_any) > timeout) {
      stopRobot();
      result->success = false;
      result->message = "Lost '" + target_class_copy + "' for > timeout";
      result->final_target_id = active_id_copy;
      goal_handle->abort(result);
      goal_active_.store(false);
      return;
    }

    // Wall-clock 20 Hz loop so cancel checks stay responsive even if Gazebo pauses
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  stopRobot();
  goal_active_.store(false);
}

}  // namespace bumperbot_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<bumperbot_vision::TargetFollowerActionServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}