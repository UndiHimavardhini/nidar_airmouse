#!/usr/bin/env python3
"""Safety filter between the path planner and PX4.

Planner velocity  ->  THIS NODE (checks LiDAR)  ->  safe velocity

Directions (ROS body frame): x = forward, y = left, +yaw = turn left.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def scan_to_points(ranges, angle_min, angle_increment, min_valid, max_valid):
    """Turn LiDAR readings into (x, y) points around the drone."""
    points = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < min_valid or r > max_valid:
            continue  # bad reading, or the drone seeing its own body
        a = angle_min + i * angle_increment
        points.append((r * math.cos(a), r * math.sin(a)))
    return points


def distance_ahead(points, vx, vy, half_width):
    """Nearest obstacle inside a straight lane pointing where we want to move.

    A lane (not a wide cone) means side walls of a 1 m corridor are ignored.
    """
    heading = math.atan2(vy, vx)
    c, s = math.cos(heading), math.sin(heading)
    nearest = math.inf
    for x, y in points:
        forward = x * c + y * s
        sideways = -x * s + y * c
        if forward > 0.0 and abs(sideways) <= half_width:
            nearest = min(nearest, forward)
    return nearest


def speed_scale(distance, stop_distance, slow_distance):
    """0 = stop, 1 = full speed, in between = slow down."""
    if distance <= stop_distance:
        return 0.0
    if distance >= slow_distance:
        return 1.0
    return (distance - stop_distance) / (slow_distance - stop_distance)


def freer_side(points):
    """+1 if there is more room on the left, -1 if more on the right."""
    def room(sign):
        d = [math.hypot(x, y) for x, y in points
             if math.radians(45) < sign * math.atan2(y, x) < math.radians(135)]
        return min(d) if d else math.inf
    return 1.0 if room(1) >= room(-1) else -1.0


class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        # Settings (values come from nav_params.yaml)
        def p(name, default):
            return self.declare_parameter(name, default).value

        self.stop_distance = p('stop_distance', 0.65)
        self.slow_distance = p('slow_distance', 1.20)
        self.half_width = p('lane_half_width', 0.35)
        self.min_valid = p('self_filter_range', 0.25)
        self.max_speed = p('cruise_speed', 0.30)
        self.turn_rate = p('turn_rate', 0.5)
        self.timeout = p('data_timeout', 0.5)
        self.lidar_yaw = p('lidar_yaw_offset', 0.0)

        self.points = []
        self.cmd = Twist()
        self.scan_time = None
        self.cmd_time = None
        self.turn_dir = 0.0  # remembered so we don't wiggle left/right

        self.create_subscription(
            LaserScan, p('scan_topic', '/scan'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Twist, p('input_cmd_topic', '/airmouse/cmd_vel_nav'), self.on_cmd, 10)
        self.cmd_pub = self.create_publisher(
            Twist, p('output_cmd_topic', '/airmouse/cmd_vel_safe'), 10)
        self.status_pub = self.create_publisher(String, '/airmouse/avoidance_status', 10)

        self.create_timer(0.05, self.control_loop)  # 20 times per second
        self.get_logger().info('Obstacle avoidance started')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_scan(self, msg):
        self.points = scan_to_points(
            msg.ranges, msg.angle_min + self.lidar_yaw, msg.angle_increment,
            max(msg.range_min, self.min_valid), msg.range_max)
        self.scan_time = self.now()

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_time = self.now()

    def fresh(self, t):
        return t is not None and self.now() - t <= self.timeout

    def control_loop(self):
        out = Twist()  # all zeros = hover
        status = 'CLEAR'

        if not self.fresh(self.cmd_time):
            status = 'NO_COMMAND'
        else:
            out.linear.z = self.cmd.linear.z  # up/down passes through
            if not self.fresh(self.scan_time) or not self.points:
                status = 'NO_LIDAR'  # blind: do not move sideways
            else:
                status = self.filter_motion(out)

        self.cmd_pub.publish(out)
        self.status_pub.publish(String(data=status))

    def filter_motion(self, out):
        vx, vy = self.cmd.linear.x, self.cmd.linear.y
        speed = math.hypot(vx, vy)
        out.angular.z = self.cmd.angular.z
        if speed < 0.01:
            self.turn_dir = 0.0
            return 'CLEAR'

        dist = distance_ahead(self.points, vx, vy, self.half_width)
        scale = speed_scale(dist, self.stop_distance, self.slow_distance)
        limit = min(1.0, self.max_speed / speed)
        out.linear.x = vx * limit * scale
        out.linear.y = vy * limit * scale

        if scale == 0.0:
            if vx > 0.0:  # blocked while going forward: turn to the open side
                if self.turn_dir == 0.0:
                    self.turn_dir = freer_side(self.points)
                out.angular.z = self.turn_dir * self.turn_rate
            return 'BLOCKED'

        self.turn_dir = 0.0
        return 'SLOW' if scale < 1.0 else 'CLEAR'


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
