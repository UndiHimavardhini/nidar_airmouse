import heapq
import math
import time

import numpy as np
from scipy.ndimage import distance_transform_edt

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class AStarPlanner:
    def __init__(self, grid):
        self.grid = grid
        self.height, self.width = grid.shape

    def is_free(self, point):
        x, y = point
        return 0 <= x < self.width and 0 <= y < self.height and self.grid[y, x] == 0

    def neighbors(self, point):
        x, y = point
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]:
            nxt = (x + dx, y + dy)
            if not self.is_free(nxt):
                continue
            if dx and dy:
                if not self.is_free((x + dx, y)) or not self.is_free((x, y + dy)):
                    continue
            yield nxt, math.hypot(dx, dy)

    def plan(self, start, goal):
        if not self.is_free(start) or not self.is_free(goal):
            return []
        queue = [(math.dist(start, goal), 0.0, start)]
        costs = {start: 0.0}
        parent = {}
        while queue:
            _, cost, current = heapq.heappop(queue)
            if cost > costs[current]:
                continue
            if current == goal:
                path = [current]
                while current in parent:
                    current = parent[current]
                    path.append(current)
                return path[::-1]
            for nxt, movement_cost in self.neighbors(current):
                new_cost = cost + movement_cost
                if new_cost < costs.get(nxt, float('inf')):
                    costs[nxt] = new_cost
                    parent[nxt] = current
                    heapq.heappush(queue, (new_cost + math.dist(nxt, goal), new_cost, nxt))
        return []


class PathPlanningNode(Node):
    def __init__(self):
        super().__init__('path_planning_node')
        self.declare_parameter('inflation_radius', 0.18)
        self.declare_parameter('planning_period', 1.0)
        self.declare_parameter('occupied_threshold', 50)
        self.declare_parameter('flight_altitude', 1.25)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('mission_topic', '/airmouse/mission_state')
        self.declare_parameter('min_goal_distance', 0.25)
        self.declare_parameter('goal_timeout', 15.0)
        self.declare_parameter('blacklist_duration', 45.0)

        self.goal_world = None
        self.goal_best_distance = float('inf')
        self.goal_progress_time = 0.0
        self.blacklist = []
        self.map_msg = None
        self.entry_position = None
        self.mission_state = 'INIT'

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, self.get_parameter('map_topic').value, self.map_callback, map_qos
        )
        self.mission_sub = self.create_subscription(
            String, self.get_parameter('mission_topic').value, self.mission_callback, 10
        )
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.waypoint_pub = self.create_publisher(PoseStamped, '/next_waypoint', 10)
        self.status_pub = self.create_publisher(String, '/planner_status', 10)
        self.timer = self.create_timer(
            self.get_parameter('planning_period').value, self.planning_callback
        )
        self.get_logger().info('NIDAR AirMouse Path Planning Node started (arena geofence active)')

    def map_callback(self, msg):
        self.map_msg = msg

    def mission_callback(self, msg):
        new_state = msg.data.strip().upper()
        if new_state == self.mission_state:
            return
        if new_state == 'INIT':
            self.entry_position = None
        self.goal_world = None
        self.blacklist.clear()
        self.mission_state = new_state

    def publish_status(self, status):
        self.status_pub.publish(String(data=status))

    def clear_path(self, status):
        msg = Path()
        if self.map_msg is not None:
            msg.header.frame_id = self.map_msg.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(msg)
        self.publish_status(status)

    def get_drone_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
            self.map_msg.header.frame_id,
            self.get_parameter('base_frame').value,
            Time()
            )
            p = transform.transform.translation
            return p.x, p.y
        except Exception:
            return None

    def map_origin_yaw(self):
        q = self.map_msg.info.origin.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def world_to_grid(self, wx, wy):
        info = self.map_msg.info
        yaw = self.map_origin_yaw()
        dx = wx - info.origin.position.x
        dy = wy - info.origin.position.y
        gx = math.cos(yaw) * dx + math.sin(yaw) * dy
        gy = -math.sin(yaw) * dx + math.cos(yaw) * dy
        return math.floor(gx / info.resolution), math.floor(gy / info.resolution)

    def grid_to_world(self, gx, gy):
        info = self.map_msg.info
        yaw = self.map_origin_yaw()
        x = (gx + 0.5) * info.resolution
        y = (gy + 0.5) * info.resolution
        return (
            info.origin.position.x + math.cos(yaw) * x - math.sin(yaw) * y,
            info.origin.position.y + math.sin(yaw) * x + math.cos(yaw) * y,
        )

    def _inside_maze_arena(self, wx, wy):
        # Ignore exterior floor outside the 15m x 15m maze (y < 0.65m is outside south wall)
        return -0.45 <= wx <= 14.45 and 0.65 <= wy <= 15.55

    def inflate_obstacles(self, grid):
        resolution = self.map_msg.info.resolution
        radius = self.get_parameter('inflation_radius').value
        threshold = self.get_parameter('occupied_threshold').value
        occupied = grid >= threshold
        blocked = (grid != 0) | occupied
        padded = np.pad(~blocked, 1, constant_values=False)
        clearance = distance_transform_edt(padded)[1:-1, 1:-1]
        return np.where(
            blocked | (clearance * resolution <= radius + resolution / math.sqrt(2)),
            100,
            0,
        )

    def find_frontiers(self, raw_grid, safe_grid):
        unknown = raw_grid == -1
        adjacent = np.zeros_like(unknown)
        adjacent[1:, :] |= unknown[:-1, :]
        adjacent[:-1, :] |= unknown[1:, :]
        adjacent[:, 1:] |= unknown[:, :-1]
        adjacent[:, :-1] |= unknown[:, 1:]
        frontier = adjacent & (raw_grid == 0)
        if not np.any(frontier):
            return []
        resolution = self.map_msg.info.resolution
        radius = self.get_parameter('inflation_radius').value
        distance = distance_transform_edt(~frontier)
        candidates = (safe_grid == 0) & (distance * resolution <= radius + 3 * resolution)
        ys, xs = np.where(candidates)
        inside = []
        for gx, gy in zip(xs.tolist(), ys.tolist()):
            wx, wy = self.grid_to_world(gx, gy)
            if self._inside_maze_arena(wx, wy):
                inside.append((gx, gy))
        return inside

    def exploration_path(self, planner, start, frontiers):
        targets = set(frontiers)
        targets.discard(start)
        minimum = self.get_parameter('min_goal_distance').value
        resolution = self.map_msg.info.resolution
        targets = {p for p in targets if math.dist(start, p) * resolution >= minimum}
        if not targets:
            return []
        queue = [(0.0, start)]
        costs = {start: 0.0}
        parent = {}
        while queue:
            cost, current = heapq.heappop(queue)
            if cost > costs[current]:
                continue
            if current in targets:
                path = [current]
                while current in parent:
                    current = parent[current]
                    path.append(current)
                return path[::-1]
            for nxt, step_cost in planner.neighbors(current):
                new_cost = cost + step_cost
                if new_cost < costs.get(nxt, float('inf')):
                    costs[nxt] = new_cost
                    parent[nxt] = current
                    heapq.heappush(queue, (new_cost, nxt))
        return []

    def retire_goal(self, now):
        if self.goal_world is not None:
            duration = self.get_parameter('blacklist_duration').value
            self.blacklist.append((self.goal_world, now + duration))
        self.goal_world = None

    def select_exploration_path(self, planner, start, position, frontiers):
        now = time.monotonic()
        self.blacklist = [(p, exp) for p, exp in self.blacklist if exp > now]
        if self.goal_world is not None:
            goal = self.world_to_grid(*self.goal_world)
            distance = math.dist(position, self.goal_world)
            if distance < self.goal_best_distance - 0.05:
                self.goal_best_distance = distance
                self.goal_progress_time = now
            path = planner.plan(start, goal)
            timeout = self.get_parameter('goal_timeout').value
            if len(path) > 1 and now - self.goal_progress_time < timeout:
                return path
            self.retire_goal(now)

        radius = self.get_parameter('min_goal_distance').value
        candidates = [
            p for p in frontiers
            if all(math.dist(self.grid_to_world(*p), old) >= radius for old, _ in self.blacklist)
        ]
        path = self.exploration_path(planner, start, candidates)
        if len(path) > 1:
            self.goal_world = self.grid_to_world(*path[-1])
            self.goal_best_distance = math.dist(position, self.goal_world)
            self.goal_progress_time = now
            self.get_logger().info(f'New exploration goal: {self.goal_world}')
        return path

    def _publish_single_waypoint(self, wx, wy, status):
        wp = PoseStamped()
        wp.header.frame_id = self.map_msg.header.frame_id
        wp.header.stamp = self.get_clock().now().to_msg()
        wp.pose.position.x = float(wx)
        wp.pose.position.y = float(wy)
        wp.pose.position.z = float(self.get_parameter('flight_altitude').value)
        wp.pose.orientation.w = 1.0
        self.waypoint_pub.publish(wp)
        self.publish_status(status)

    def publish_path(self, cells):
        path_msg = Path()
        path_msg.header.frame_id = self.map_msg.header.frame_id
        path_msg.header.stamp = self.get_clock().now().to_msg()
        altitude = self.get_parameter('flight_altitude').value
        for gx, gy in cells:
            wx, wy = self.grid_to_world(gx, gy)
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = altitude
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        self.path_pub.publish(path_msg)
        if len(path_msg.poses) > 1:
            self.waypoint_pub.publish(path_msg.poses[min(6, len(path_msg.poses) - 1)])

    def _room_waypoints(self, start, planner, position):
        rooms = [
            (1.50, 2.60), (6.50, 1.60), (11.50, 2.60),
            (1.50, 9.60), (7.50, 8.60), (12.50, 10.60),
        ]
        for rx, ry in rooms:
            if any(math.dist((rx, ry), old) < 1.5 for old, _ in self.blacklist):
                continue
            if math.dist(position, (rx, ry)) < 0.75:
                continue
            goal = self.world_to_grid(rx, ry)
            path = planner.plan(start, goal)
            if len(path) > 1:
                self.goal_world = (rx, ry)
                self.goal_best_distance = math.dist(position, self.goal_world)
                self.goal_progress_time = time.monotonic()
                return path
        return []

    def planning_callback(self):
        if self.map_msg is None:
            self.clear_path('WAITING_FOR_MAP')
            return
        position = self.get_drone_position()
        if position is None:
            self.clear_path('WAITING_FOR_TF')
            return
        if self.entry_position is None and self.mission_state in ('INIT', 'TAKEOFF'):
            self.entry_position = position
        if self.mission_state not in ('EXPLORE', 'RETURN_EXIT'):
            self.clear_path('IDLE')
            return

        # Guide straight through the exterior launch pad -> entrance throat (x=0.0, y=1.8)
        if self.mission_state == 'EXPLORE' and position[1] < 2.75:
            self._publish_single_waypoint(0.0, 3.10, 'ENTERING_MAZE')
            return

        info = self.map_msg.info
        raw_grid = np.array(self.map_msg.data, dtype=np.int16).reshape((info.height, info.width))
        safe_grid = self.inflate_obstacles(raw_grid)
        planner = AStarPlanner(safe_grid)
        start = self.world_to_grid(*position)

        if not planner.is_free(start):
            self.clear_path('START_BLOCKED')
            return

        if self.mission_state == 'RETURN_EXIT':
            if self.entry_position is None:
                self.clear_path('ENTRY_NOT_SAVED')
                return
            goal = self.world_to_grid(*self.entry_position)
            path = planner.plan(start, goal)
            if not path:
                self.clear_path('RETURN_PATH_BLOCKED')
                return
            if len(path) == 1:
                self.clear_path('EXIT_REACHED')
                return
            self.publish_path(path)
            self.publish_status('RETURNING_TO_EXIT')
        elif self.mission_state == 'EXPLORE':
            frontiers = self.find_frontiers(raw_grid, safe_grid)
            path = self.select_exploration_path(planner, start, position, frontiers)
            if not path:
                self.clear_path('NO_REACHABLE_FRONTIER')
                return
            self.publish_path(path)
            self.publish_status('EXPLORING')


def main(args=None):
    rclpy.init(args=args)
    node = PathPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
