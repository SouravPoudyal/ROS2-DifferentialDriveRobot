#include "bumperbot_planning/a_star_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <tuple>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace bumperbot_planning
{

void AStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  name_ = name;
  tf_ = tf;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".allow_diagonal", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".allow_unknown", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".lethal_cost",
    rclcpp::ParameterValue(static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".cost_weight", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".smoother_id", rclcpp::ParameterValue("simple_smoother"));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".check_for_collisions", rclcpp::ParameterValue(true));

  node_->get_parameter(name_ + ".allow_diagonal", allow_diagonal_);
  node_->get_parameter(name_ + ".allow_unknown", allow_unknown_);
  node_->get_parameter(name_ + ".lethal_cost", lethal_cost_);
  node_->get_parameter(name_ + ".cost_weight", cost_weight_);
  node_->get_parameter(name_ + ".smoother_id", smoother_id_);
  node_->get_parameter(name_ + ".check_for_collisions", check_for_collisions_);

  smooth_node_ = std::make_shared<rclcpp::Node>(name_ + "_smoother_client");
  smooth_client_ =
    rclcpp_action::create_client<nav2_msgs::action::SmoothPath>(smooth_node_, "smooth_path");

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured AStarPlanner '%s' (diagonal=%s, allow_unknown=%s, lethal_cost=%d, cost_weight=%.3f)",
    name_.c_str(), allow_diagonal_ ? "true" : "false",
    allow_unknown_ ? "true" : "false", lethal_cost_, cost_weight_);
}

void AStarPlanner::cleanup()
{
  RCLCPP_INFO(node_->get_logger(), "Cleaning up AStarPlanner '%s'", name_.c_str());
  smooth_client_.reset();
  smooth_node_.reset();
}

void AStarPlanner::activate()
{
  if (!smooth_client_->wait_for_action_server(std::chrono::seconds(2))) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Action server 'smooth_path' not available yet; returning unsmoothed paths until ready.");
  }
  RCLCPP_INFO(node_->get_logger(), "Activating AStarPlanner '%s'", name_.c_str());
}

void AStarPlanner::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "Deactivating AStarPlanner '%s'", name_.c_str());
}

bool AStarPlanner::isCellFree(unsigned int mx, unsigned int my) const
{
  const unsigned char cost = costmap_->getCost(mx, my);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown_;
  }
  return static_cast<int>(cost) < lethal_cost_;
}

double AStarPlanner::computeHeuristic(int x1, int y1, int x2, int y2) const
{
  const double dx = std::abs(x1 - x2);
  const double dy = std::abs(y1 - y2);
  if (allow_diagonal_) {
    // Octile distance for 8-connected grid
    return std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy);
  }
  return dx + dy;
}

nav_msgs::msg::Path AStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    RCLCPP_ERROR(
      node_->get_logger(), "Start/goal frames must match global frame '%s'",
      global_frame_.c_str());
    return path;
  }

  unsigned int start_mx, start_my, goal_mx, goal_my;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my) ||
      !costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my))
  {
    RCLCPP_WARN(node_->get_logger(), "Start or goal pose is outside costmap bounds.");
    return path;
  }

  if (!isCellFree(goal_mx, goal_my)) {
    RCLCPP_WARN(
      node_->get_logger(), "Goal cell is blocked (cost=%u, lethal_cost=%d).",
      costmap_->getCost(goal_mx, goal_my), lethal_cost_);
    return path;
  }

  const int size_x = static_cast<int>(costmap_->getSizeInCellsX());
  const int size_y = static_cast<int>(costmap_->getSizeInCellsY());
  const int total_cells = size_x * size_y;

  auto toIdx = [size_x](int x, int y) { return y * size_x + x; };

  std::vector<std::tuple<int, int, double>> dirs = {
    {-1, 0, 1.0}, {1, 0, 1.0}, {0, -1, 1.0}, {0, 1, 1.0}
  };
  if (allow_diagonal_) {
    const double diag = std::sqrt(2.0);
    dirs.emplace_back(-1, -1, diag);
    dirs.emplace_back(-1,  1, diag);
    dirs.emplace_back( 1, -1, diag);
    dirs.emplace_back( 1,  1, diag);
  }

  std::vector<double> best_cost(total_cells, std::numeric_limits<double>::infinity());
  std::vector<int> parent(total_cells, -1);
  std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> open_set;

  const int sx = static_cast<int>(start_mx);
  const int sy = static_cast<int>(start_my);
  const int gx = static_cast<int>(goal_mx);
  const int gy = static_cast<int>(goal_my);

  const int start_idx = toIdx(sx, sy);
  best_cost[start_idx] = 0.0;
  open_set.push(AStarNode{sx, sy, 0.0, computeHeuristic(sx, sy, gx, gy)});

  bool goal_found = false;
  int expansions = 0;

  while (!open_set.empty() && rclcpp::ok()) {
    const AStarNode cur = open_set.top();
    open_set.pop();

    const int cur_idx = toIdx(cur.x, cur.y);
    if (cur.cost > best_cost[cur_idx]) {
      continue;  // Lazy deletion
    }

    ++expansions;
    if (cur.x == gx && cur.y == gy) {
      goal_found = true;
      break;
    }

    for (const auto & [dx, dy, step_cost] : dirs) {
      const int nx = cur.x + dx;
      const int ny = cur.y + dy;
      if (nx < 0 || ny < 0 || nx >= size_x || ny >= size_y) {
        continue;
      }
      if (!isCellFree(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny))) {
        continue;
      }
      // Prevent diagonal corner-cutting through adjacent lethal/inscribed cells
      if (dx != 0 && dy != 0) {
        if (!isCellFree(static_cast<unsigned int>(cur.x + dx), static_cast<unsigned int>(cur.y)) ||
            !isCellFree(static_cast<unsigned int>(cur.x), static_cast<unsigned int>(cur.y + dy)))
        {
          continue;
        }
      }

      const unsigned char raw_cost = costmap_->getCost(
        static_cast<unsigned int>(nx), static_cast<unsigned int>(ny));
      const double cell_penalty =
        (raw_cost == nav2_costmap_2d::NO_INFORMATION) ? 0.0 : (raw_cost * cost_weight_);
      const double new_cost = cur.cost + step_cost + cell_penalty;
      const int n_idx = toIdx(nx, ny);

      if (new_cost < best_cost[n_idx]) {
        best_cost[n_idx] = new_cost;
        parent[n_idx] = cur_idx;
        open_set.push(AStarNode{nx, ny, new_cost, computeHeuristic(nx, ny, gx, gy)});
      }
    }
  }

  if (!goal_found) {
    RCLCPP_WARN(node_->get_logger(), "AStarPlanner: no path found to goal.");
    return path;
  }

  RCLCPP_DEBUG(node_->get_logger(), "AStarPlanner expanded %d cells.", expansions);

  int idx = toIdx(gx, gy);
  while (idx != -1) {
    const unsigned int mx = static_cast<unsigned int>(idx % size_x);
    const unsigned int my = static_cast<unsigned int>(idx / size_x);
    double wx, wy;
    costmap_->mapToWorld(mx, my, wx, wy);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);

    idx = parent[idx];
  }

  std::reverse(path.poses.begin(), path.poses.end());
  if (!path.poses.empty()) {
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  if (smooth_client_ && smooth_client_->action_server_is_ready()) {
    nav2_msgs::action::SmoothPath::Goal smooth_goal;
    smooth_goal.path = path;
    smooth_goal.smoother_id = smoother_id_;
    smooth_goal.check_for_collisions = check_for_collisions_;
    smooth_goal.max_smoothing_duration = rclcpp::Duration::from_seconds(2.0);

    auto goal_future = smooth_client_->async_send_goal(smooth_goal);
    if (rclcpp::spin_until_future_complete(
          smooth_node_, goal_future, std::chrono::seconds(2)) ==
        rclcpp::FutureReturnCode::SUCCESS)
    {
      auto goal_handle = goal_future.get();
      if (goal_handle) {
        auto result_future = smooth_client_->async_get_result(goal_handle);
        if (rclcpp::spin_until_future_complete(
              smooth_node_, result_future, std::chrono::seconds(2)) ==
            rclcpp::FutureReturnCode::SUCCESS)
        {
          auto wrapped_result = result_future.get();
          if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED &&
              !wrapped_result.result->path.poses.empty())
          {
            path = wrapped_result.result->path;
            RCLCPP_INFO(node_->get_logger(), "Path smoothed successfully.");
          } else {
            RCLCPP_WARN(node_->get_logger(), "Path smoothing failed or returned empty.");
          }
        } else {
          RCLCPP_WARN(node_->get_logger(), "Timed out waiting for smooth_path result.");
        }
      }
    } else {
      RCLCPP_WARN(node_->get_logger(), "Timed out waiting for smooth_path goal response.");
    }
  }

  return path;
}

}  // namespace bumperbot_planning

PLUGINLIB_EXPORT_CLASS(bumperbot_planning::AStarPlanner, nav2_core::GlobalPlanner)