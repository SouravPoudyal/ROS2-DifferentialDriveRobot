#!/usr/bin/env python3

import heapq
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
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

        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("allow_diagonal", True)
        self.declare_parameter("lethal_cost", 99)
        self.declare_parameter("visited_pub_interval", 100)

        map_topic = self.get_parameter("map_topic").get_parameter_value().string_value
        self.allow_diagonal = self.get_parameter("allow_diagonal").get_parameter_value().bool_value
        self.lethal_cost = self.get_parameter("lethal_cost").get_parameter_value().integer_value
        self.visited_pub_interval = (
            self.get_parameter("visited_pub_interval").get_parameter_value().integer_value
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.map_sub = self.create_subscription(
            OccupancyGrid, map_topic, self.map_callback, latched_qos
        )
        self.pose_sub = self.create_subscription(
            PoseStamped, "/goal_pose", self.goal_callback, 10
        )

        self.path_pub = self.create_publisher(Path, "/a_star/path", latched_qos)
        self.map_pub = self.create_publisher(OccupancyGrid, "/a_star/visited_map", latched_qos)

        self.map_ = None
        self.visited_map_ = OccupancyGrid()

        self.get_logger().info(
            f"AStarPlanner initialized (map_topic='{map_topic}', allow_diagonal={self.allow_diagonal})"
        )

    def map_callback(self, map_msg: OccupancyGrid):
        self.map_ = map_msg
        self.visited_map_.header.frame_id = map_msg.header.frame_id
        self.visited_map_.info = map_msg.info
        self.visited_map_.data = [-1] * (map_msg.info.height * map_msg.info.width)
        self.get_logger().info(
            f"Map received ({map_msg.info.width}x{map_msg.info.height} @ {map_msg.info.resolution:.3f} m/px)"
        )

    def goal_callback(self, pose: PoseStamped):
        if self.map_ is None:
            self.get_logger().error("No map received!")
            return

        if pose.header.frame_id and pose.header.frame_id != self.map_.header.frame_id:
            self.get_logger().warn(
                f"Goal frame '{pose.header.frame_id}' differs from map frame '{self.map_.header.frame_id}'."
            )

        self.visited_map_.data = [-1] * (self.visited_map_.info.height * self.visited_map_.info.width)

        try:
            map_to_base_tf = self.tf_buffer.lookup_transform(
                self.map_.header.frame_id, "base_footprint", rclpy.time.Time()
            )
        except TransformException as ex:
            self.get_logger().error(f"Could not transform from map to base_footprint: {ex}")
            return

        map_to_base_pose = Pose()
        map_to_base_pose.position.x = map_to_base_tf.transform.translation.x
        map_to_base_pose.position.y = map_to_base_tf.transform.translation.y
        map_to_base_pose.orientation = map_to_base_tf.transform.rotation

        path = self.plan(map_to_base_pose, pose.pose)
        if path.poses:
            self.get_logger().info(f"Shortest path found ({len(path.poses)} waypoints)!")
            self.path_pub.publish(path)
        else:
            self.get_logger().warn("No path found to the goal.")

    def plan(self, start: Pose, goal: Pose) -> Path:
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
        path.header.frame_id = self.map_.header.frame_id
        path.header.stamp = now

        start_node = self.world_to_grid(start)
        goal_node = self.world_to_grid(goal)

        if not self.pose_on_map(start_node) or not self.pose_on_map(goal_node):
            self.get_logger().warn("Start or goal pose is outside map bounds.")
            return path

        if not self.is_cell_free(goal_node):
            self.get_logger().warn("Goal cell is occupied or unknown.")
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

            self.visited_map_.data[self.pose_to_cell(active_node)] = -106
            expansions += 1
            if self.visited_pub_interval > 0 and expansions % self.visited_pub_interval == 0:
                self.visited_map_.header.stamp = self.get_clock().now().to_msg()
                self.map_pub.publish(self.visited_map_)

            if active_node == goal_node:
                goal_found = True
                break

            for dir_x, dir_y, step_cost in explore_directions:
                new_node = active_node + (dir_x, dir_y)
                if not self.pose_on_map(new_node) or not self.is_cell_free(new_node):
                    continue

                # Prevent diagonal corner-cutting through adjacent obstacle cells
                if dir_x != 0 and dir_y != 0:
                    if not (
                        self.is_cell_free(GraphNode(active_node.x + dir_x, active_node.y))
                        and self.is_cell_free(GraphNode(active_node.x, active_node.y + dir_y))
                    ):
                        continue

                cell_cost = self.map_.data[self.pose_to_cell(new_node)]
                new_cost = active_node.cost + step_cost + cell_cost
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
            pose_stamped.header.frame_id = self.map_.header.frame_id
            pose_stamped.header.stamp = now
            pose_stamped.pose = self.grid_to_world(active_node)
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

    def pose_on_map(self, node: GraphNode) -> bool:
        return 0 <= node.x < self.map_.info.width and 0 <= node.y < self.map_.info.height

    def is_cell_free(self, node: GraphNode) -> bool:
        cell_cost = self.map_.data[self.pose_to_cell(node)]
        return 0 <= cell_cost < self.lethal_cost

    def world_to_grid(self, pose: Pose) -> GraphNode:
        grid_x = math.floor(
            (pose.position.x - self.map_.info.origin.position.x) / self.map_.info.resolution
        )
        grid_y = math.floor(
            (pose.position.y - self.map_.info.origin.position.y) / self.map_.info.resolution
        )
        return GraphNode(grid_x, grid_y)

    def grid_to_world(self, node: GraphNode) -> Pose:
        pose = Pose()
        pose.position.x = (
            (node.x + 0.5) * self.map_.info.resolution + self.map_.info.origin.position.x
        )
        pose.position.y = (
            (node.y + 0.5) * self.map_.info.resolution + self.map_.info.origin.position.y
        )
        return pose

    def pose_to_cell(self, node: GraphNode) -> int:
        return node.y * self.map_.info.width + node.x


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