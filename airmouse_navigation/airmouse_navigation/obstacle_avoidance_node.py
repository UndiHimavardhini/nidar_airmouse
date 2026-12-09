#!/usr/bin/env python3
"""Safety filter with smooth damped corridor centering, 360-deg guard shield, and forward lane check."""
import math
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def scan_to_points(ranges, angle_min, angle_increment, min_valid, max_valid):
    points = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < min_valid or r > max_valid:
            continue
        a = angle_min + i * angle_increment
        points.append((r * math.cos(a), r * math.sin(a)))
    return points


def distance_ahead(points, vx, vy, half_width):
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
    if distance <= stop_distance:
        return 0.0
    if distance >= slow_distance:
        return 1.0
    return (distance - stop_distance) / (slow_distance - stop_distance)


def freer_side(points):
    def room(sign):
        d = [math.hypot(x, y) for x, y in points
             if math.radians(45) < sign * math.atan2(y, x) < math.radians(135)]
        return min(d) if d else math.inf
    return 1.0 if room(1) >= room(-1) else -1.0


class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.stop_distance = p('stop_distance', 0.60)
        self.slow_distance = p('slow_distance', 1.15)
        self.half_width = p('lane_half_width', 0.34)
        self.min_valid = p('self_filter_range', 0.18)
        self.max_speed = p('cruise_speed', 0.25)
        self.turn_rate = p('turn_rate', 0.40)
        self.timeout = p('data_timeout', 0.5)
        self.lidar_yaw = p('lidar_yaw_offset', 0.0)

        self.points = []
        self.cmd = Twist()
        self.scan_time = None
        self.cmd_time = None
        self.turn_dir = 0.0

        self.create_subscription(
            LaserScan, p('scan_topic', '/scan'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Twist, p('input_cmd_topic', '/airmouse/cmd_vel_nav'), self.on_cmd, 10)
        self.cmd_pub = self.create_publisher(
            Twist, p('output_cmd_topic', '/airmouse/cmd_vel_safe'), 10)
        self.status_pub = self.create_publisher(String, '/airmouse/avoidance_status', 10)

        self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Obstacle avoidance started (damped corridor centering active)')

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
        out = Twist()
        if not self.fresh(self.cmd_time):
            status = 'NO_COMMAND'
        else:
            out.linear.z = self.cmd.linear.z
            if not self.fresh(self.scan_time) or not self.points:
                status = 'NO_LIDAR'
            else:
                status = self.filter_motion(out)

        self.cmd_pub.publish(out)
        self.status_pub.publish(String(data=status))

    def filter_motion(self, out):
        vx, vy = self.cmd.linear.x, self.cmd.linear.y
        speed = math.hypot(vx, vy)
        out.angular.z = self.cmd.angular.z

        # 1. Soft prop-guard repulsion only if a wall comes closer than 0.36 m
        closest_pt = min(self.points, key=lambda pt: pt[0] ** 2 + pt[1] ** 2)
        closest_d = math.hypot(closest_pt[0], closest_pt[1])
        guard_vx, guard_vy = 0.0, 0.0
        if 1e-3 < closest_d < 0.36:
            push = min(0.10, (0.36 - closest_d) * 0.8)
            guard_vx = -(closest_pt[0] / closest_d) * push
            guard_vy = -(closest_pt[1] / closest_d) * push

        if speed < 0.01:
            self.turn_dir = 0.0
            out.linear.x = guard_vx
            out.linear.y = guard_vy
            return 'GUARD_REPEL' if closest_d < 0.36 else 'CLEAR'

        # 2. Smooth damped corridor centering (balance left vs right wall inside 1.0 m passages)
        left_d = [abs(y) for x, y in self.points if 0.18 < y < 0.62 and -0.15 < x < 0.45]
        right_d = [abs(y) for x, y in self.points if -0.62 < y < -0.18 and -0.15 < x < 0.45]
        left_min = min(left_d) if left_d else math.inf
        right_min = min(right_d) if right_d else math.inf

        nudge_y = 0.0
        if left_min < 0.60 and right_min < 0.60:
            err = left_min - right_min  # >0 means closer to right wall -> nudge left (+y)
            if abs(err) > 0.04:
                nudge_y = max(-0.06, min(0.06, 0.30 * err))
        elif left_min < 0.38:
            nudge_y = -min(0.09, (0.38 - left_min) * 0.6)
        elif right_min < 0.38:
            nudge_y = min(0.09, (0.38 - right_min) * 0.6)

        # 3. Forward lane speed scaling
        dist = distance_ahead(self.points, vx, vy, self.half_width)
        scale = speed_scale(dist, self.stop_distance, self.slow_distance)
        limit = min(1.0, self.max_speed / speed)
        out.linear.x = max(-self.max_speed, min(self.max_speed, vx * limit * scale + guard_vx))
        out.linear.y = max(-self.max_speed, min(self.max_speed, vy * limit * scale + nudge_y + guard_vy))

        if scale == 0.0:
            if vx > 0.0:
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
