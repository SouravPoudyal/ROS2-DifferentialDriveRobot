#!/usr/bin/env python3

import heapq
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from tf2_ros import Buffer, TransformException, TransformListener


class GraphNode:
    def __init__(self, x: int, y: int, cost: float = 0.0, heuristic: float = 0.0, prev=None):
        self.x = x
        self.y = y
        self.cost = cost
        self.heuristic = heuristic
        self.prev = prev

    def __lt__(self, other):
        f_self = self.cost + self.heuristic
        f_other = other.cost + other.heuristic
        if f_self == f_other:
            return self.heuristic < other.heuristic  # Tie-break toward goal
        return f_self < f_other

    def __eq__(self, other):
        return self.x == other.x and self.y == other.y

    def __hash__(self):
        return hash((self.x, self.y))

    def __add__(self, other):
        return GraphNode(self.x + other[0], self.y + other[1])


class AStarPlanner(Node):
    def __init__(self):
        super().__init__("a_star_node")

        self.declare_parameter("map_topic", "/costmap/costmap")
        self.declare_parameter("path_topic", "/a_star/path")
        self.declare_parameter("allow_diagonal", True)
        self.declare_parameter("lethal_cost", 99)       # 99 = inscribed, 100 = lethal
        self.declare_parameter("cost_weight", 0.2)      # Scales 1..98 inflation costs vs 1.0 step
        self.declare_parameter("allow_unknown", False)  # True allows traversing -1 cells
        self.declare_parameter("visited_pub_interval", 500)

        self.declare_parameter("enable_dynamic_replan", True)
        self.declare_parameter("replan_cooldown", 1.0)
        self.declare_parameter("replan_cost_threshold", 85)
        self.declare_parameter("goal_reached_tolerance", 0.20)

        self.enable_dynamic_replan = (
            self.get_parameter("enable_dynamic_replan").get_parameter_value().bool_value
        )
        self.replan_cooldown = (
            self.get_parameter("replan_cooldown").get_parameter_value().double_value
        )
        self.replan_cost_threshold = (
            self.get_parameter("replan_cost_threshold").get_parameter_value().integer_value
        )
        self.goal_reached_tolerance = (
            self.get_parameter("goal_reached_tolerance").get_parameter_value().double_value
        )

        self.active_goal = None
        self.active_path = None
        self.last_replan_time = 0.0

        map_topic = self.get_parameter("map_topic").get_parameter_value().string_value
        path_topic = self.get_parameter("path_topic").get_parameter_value().string_value
        self.allow_diagonal = self.get_parameter("allow_diagonal").get_parameter_value().bool_value
        self.lethal_cost = self.get_parameter("lethal_cost").get_parameter_value().integer_value
        self.cost_weight = self.get_parameter("cost_weight").get_parameter_value().double_value
        self.allow_unknown = self.get_parameter("allow_unknown").get_parameter_value().bool_value
        self.visited_pub_interval = (
            self.get_parameter("visited_pub_interval").get_parameter_value().integer_value
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # nav2_costmap_2d publishes with TRANSIENT_LOCAL + RELIABLE; depth=1 avoids stale queues
        costmap_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        latched_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.map_sub = self.create_subscription(
            OccupancyGrid, map_topic, self.map_callback, costmap_qos
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, "/goal_pose", self.goal_callback, 10
        )

        self.path_pub = self.create_publisher(Path, path_topic, latched_qos)
        self.map_pub = self.create_publisher(OccupancyGrid, "/a_star/visited_map", latched_qos)

        self.map_ = None
        self.visited_map_ = OccupancyGrid()
        self._map_logged = False

        self.get_logger().info(
            f"AStarPlanner initialized (map_topic='{map_topic}', "
            f"allow_diagonal={self.allow_diagonal}, lethal_cost={self.lethal_cost}, "
            f"cost_weight={self.cost_weight}, dynamic_replan={self.enable_dynamic_replan})"
        )

    def map_callback(self, map_msg: OccupancyGrid):
        dims_changed = (
            self.map_ is None
            or map_msg.info.width != self.map_.info.width
            or map_msg.info.height != self.map_.info.height
        )
        self.map_ = map_msg
        if not self._map_logged or dims_changed:
            self._map_logged = True
            self.get_logger().info(
                f"Costmap received ({map_msg.info.width}x{map_msg.info.height} "
                f"@ {map_msg.info.resolution:.3f} m/px, frame='{map_msg.header.frame_id}')"
            )

        if not self.enable_dynamic_replan or self.active_goal is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if (now - self.last_replan_time) < self.replan_cooldown:
            return

        blocked, max_cost = self.is_active_path_blocked()
        if blocked:
            self.get_logger().info(
                f"Active path blocked (cell cost={max_cost} >= {self.replan_cost_threshold}); replanning..."
            )
            self.last_replan_time = now
            self.goal_callback(self.active_goal)

    def goal_callback(self, pose: PoseStamped):
        if self.map_ is None:
            self.get_logger().error("No costmap received yet!")
            return

        self.active_goal = pose
        self.last_replan_time = self.get_clock().now().nanoseconds * 1e-9

        # Snapshot current costmap so dimensions/data stay consistent during planning
        costmap = self.map_

        if pose.header.frame_id and pose.header.frame_id != costmap.header.frame_id:
            self.get_logger().warn(
                f"Goal frame '{pose.header.frame_id}' differs from costmap frame '{costmap.header.frame_id}'."
            )

        self.visited_map_.header.frame_id = costmap.header.frame_id
        self.visited_map_.info = costmap.info
        self.visited_map_.data = [-1] * (costmap.info.height * costmap.info.width)

        try:
            map_to_base_tf = self.tf_buffer.lookup_transform(
                costmap.header.frame_id, "base_footprint", rclpy.time.Time()
            )
        except TransformException as ex:
            self.get_logger().error(
                f"Could not transform from {costmap.header.frame_id} to base_footprint: {ex}"
            )
            return

        map_to_base_pose = Pose()
        map_to_base_pose.position.x = map_to_base_tf.transform.translation.x
        map_to_base_pose.position.y = map_to_base_tf.transform.translation.y
        map_to_base_pose.orientation = map_to_base_tf.transform.rotation

        path = self.plan(costmap, map_to_base_pose, pose.pose)
        if path.poses:
            self.active_path = path
            self.get_logger().info(f"Shortest path found ({len(path.poses)} waypoints)!")
            self.path_pub.publish(path)
        else:
            self.get_logger().warn("No path found to the goal.")

    def plan(self, costmap: OccupancyGrid, start: Pose, goal: Pose) -> Path:
        explore_directions = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
        ]
        if self.allow_diagonal:
            diag = math.sqrt(2.0)
            explore_directions.extend([
                (-1, -1, diag),
                (-1, 1, diag),
                (1, -1, diag),
                (1, 1, diag),
            ])

        path = Path()
        now = self.get_clock().now().to_msg()
        path.header.frame_id = costmap.header.frame_id
        path.header.stamp = now

        start_node = self.world_to_grid(costmap, start)
        goal_node = self.world_to_grid(costmap, goal)

        if not self.pose_on_map(costmap, start_node) or not self.pose_on_map(costmap, goal_node):
            self.get_logger().warn("Start or goal pose is outside costmap bounds.")
            return path

        if not self.is_cell_free(costmap, goal_node):
            goal_cost = costmap.data[self.pose_to_cell(costmap, goal_node)]
            self.get_logger().warn(
                f"Goal cell is blocked (cost={goal_cost}, lethal_cost={self.lethal_cost})."
            )
            return path

        start_node.heuristic = self.compute_heuristic(start_node, goal_node)

        pending_nodes = []
        heapq.heappush(pending_nodes, start_node)
        best_cost = {(start_node.x, start_node.y): 0.0}

        goal_found = False
        active_node = None
        expansions = 0

        while pending_nodes and rclpy.ok():
            active_node = heapq.heappop(pending_nodes)
            active_key = (active_node.x, active_node.y)

            # Skip stale priority queue entries (lazy deletion)
            if active_node.cost > best_cost.get(active_key, float("inf")):
                continue

            self.visited_map_.data[self.pose_to_cell(costmap, active_node)] = -106
            expansions += 1
            if self.visited_pub_interval > 0 and expansions % self.visited_pub_interval == 0:
                self.visited_map_.header.stamp = self.get_clock().now().to_msg()
                self.map_pub.publish(self.visited_map_)

            if active_node == goal_node:
                goal_found = True
                break

            for dir_x, dir_y, step_cost in explore_directions:
                new_node = active_node + (dir_x, dir_y)
                if not self.pose_on_map(costmap, new_node) or not self.is_cell_free(costmap, new_node):
                    continue

                # Prevent diagonal corner-cutting through adjacent lethal/inscribed cells
                if dir_x != 0 and dir_y != 0:
                    if not (
                        self.is_cell_free(costmap, GraphNode(active_node.x + dir_x, active_node.y))
                        and self.is_cell_free(costmap, GraphNode(active_node.x, active_node.y + dir_y))
                    ):
                        continue

                raw_cost = costmap.data[self.pose_to_cell(costmap, new_node)]
                cell_penalty = max(0, raw_cost) * self.cost_weight
                new_cost = active_node.cost + step_cost + cell_penalty
                new_key = (new_node.x, new_node.y)

                if new_cost < best_cost.get(new_key, float("inf")):
                    best_cost[new_key] = new_cost
                    new_node.cost = new_cost
                    new_node.heuristic = self.compute_heuristic(new_node, goal_node)
                    new_node.prev = active_node
                    heapq.heappush(pending_nodes, new_node)

        self.visited_map_.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(self.visited_map_)

        if not goal_found:
            return path

        self.get_logger().info(f"A* expanded {expansions} cells.")

        while active_node is not None and rclpy.ok():
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = costmap.header.frame_id
            pose_stamped.header.stamp = now
            pose_stamped.pose = self.grid_to_world(costmap, active_node)
            path.poses.append(pose_stamped)
            active_node = active_node.prev

        path.poses.reverse()
        return path

    def compute_heuristic(self, node: GraphNode, goal_node: GraphNode) -> float:
        dx = abs(node.x - goal_node.x)
        dy = abs(node.y - goal_node.y)
        if self.allow_diagonal:
            # Octile distance: exact minimum cost on an 8-connected grid
            return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)
        return float(dx + dy)

    def pose_on_map(self, costmap: OccupancyGrid, node: GraphNode) -> bool:
        return 0 <= node.x < costmap.info.width and 0 <= node.y < costmap.info.height

    def is_cell_free(self, costmap: OccupancyGrid, node: GraphNode) -> bool:
        cell_cost = costmap.data[self.pose_to_cell(costmap, node)]
        if cell_cost < 0:
            return self.allow_unknown
        return cell_cost < self.lethal_cost

    def world_to_grid(self, costmap: OccupancyGrid, pose: Pose) -> GraphNode:
        grid_x = math.floor(
            (pose.position.x - costmap.info.origin.position.x) / costmap.info.resolution
        )
        grid_y = math.floor(
            (pose.position.y - costmap.info.origin.position.y) / costmap.info.resolution
        )
        return GraphNode(grid_x, grid_y)

    def grid_to_world(self, costmap: OccupancyGrid, node: GraphNode) -> Pose:
        pose = Pose()
        pose.position.x = (
            (node.x + 0.5) * costmap.info.resolution + costmap.info.origin.position.x
        )
        pose.position.y = (
            (node.y + 0.5) * costmap.info.resolution + costmap.info.origin.position.y
        )
        return pose

    def pose_to_cell(self, costmap: OccupancyGrid, node: GraphNode) -> int:
        return node.y * costmap.info.width + node.x

    def is_active_path_blocked(self):
        if self.map_ is None or self.active_goal is None or self.active_path is None:
            return False, 0

        if not self.active_path.poses:
            return False, 0

        # 1. Get current robot pose in map frame
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_.header.frame_id,
                "base_footprint",
                rclpy.time.Time(),
            )
        except TransformException:
            return False, 0

        rx = tf.transform.translation.x
        ry = tf.transform.translation.y

        # 2. Stop monitoring once the robot reaches the active goal
        gx = self.active_goal.pose.position.x
        gy = self.active_goal.pose.position.y
        if math.hypot(gx - rx, gy - ry) <= self.goal_reached_tolerance:
            self.active_goal = None
            self.active_path = None
            return False, 0

        # 3. Find the closest waypoint on the active path
        closest_idx = min(
            range(len(self.active_path.poses)),
            key=lambda i: math.hypot(
                self.active_path.poses[i].pose.position.x - rx,
                self.active_path.poses[i].pose.position.y - ry,
            ),
        )

        # 4. Scan remaining waypoints ahead of the robot against the latest costmap
        res = self.map_.info.resolution
        ox = self.map_.info.origin.position.x
        oy = self.map_.info.origin.position.y
        w = self.map_.info.width
        h = self.map_.info.height

        for pose_stamped in self.active_path.poses[closest_idx:]:
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y
            # Skip cells directly under the robot center to avoid wall-halo replan loops
            if math.hypot(px - rx, py - ry) < 0.10:
                continue
            mx = math.floor((px - ox) / res)
            my = math.floor((py - oy) / res)
            if mx < 0 or my < 0 or mx >= w or my >= h:
                continue
            cost = self.map_.data[my * w + mx]
            if cost >= self.replan_cost_threshold:
                return True, cost

        return False, 0


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()