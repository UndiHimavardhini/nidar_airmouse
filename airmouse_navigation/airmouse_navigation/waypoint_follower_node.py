#!/usr/bin/env python3
"""Converts /next_waypoint into body-frame velocity commands with rotate-first cornering."""
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def _clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


class WaypointFollowerNode(Node):
    def __init__(self):
        super().__init__('waypoint_follower_node')

        self.declare_parameter('cruise_speed', 0.28)
        self.declare_parameter('kp_linear', 0.85)
        self.declare_parameter('kp_yaw', 1.1)
        self.declare_parameter('max_yaw_rate', 0.45)
        self.declare_parameter('turn_align_rad', 0.38)
        self.declare_parameter('waypoint_timeout', 3.0)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')

        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.kp_linear = float(self.get_parameter('kp_linear').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)
        self.turn_align_rad = float(self.get_parameter('turn_align_rad').value)
        self.wp_timeout = float(self.get_parameter('waypoint_timeout').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.mission_state = 'INIT'
        self.planner_status = 'IDLE'
        self.waypoint = None
        self.wp_time = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/airmouse/mission_state', self.on_mission, 10)
        self.create_subscription(String, '/planner_status', self.on_planner_status, 10)
        self.create_subscription(PoseStamped, '/next_waypoint', self.on_waypoint, 10)

        self.cmd_pub = self.create_publisher(Twist, '/airmouse/cmd_vel_nav', 10)
        self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Waypoint follower started (rotate-first corner alignment active)')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_mission(self, msg: String):
        self.mission_state = msg.data.strip().upper()

    def on_planner_status(self, msg: String):
        self.planner_status = msg.data.strip().upper()

    def on_waypoint(self, msg: PoseStamped):
        self.waypoint = msg
        self.wp_time = self._now()

    def control_loop(self):
        if self.mission_state not in ('EXPLORE', 'RETURN_EXIT'):
            return

        cmd = Twist()
        wp_fresh = (
            self.waypoint is not None
            and self.wp_time is not None
            and (self._now() - self.wp_time) <= self.wp_timeout
        )

        if not wp_fresh or self.planner_status == 'WAITING_FOR_MAP':
            cmd.angular.z = 0.25
            self.cmd_pub.publish(cmd)
            return
        if self.planner_status == 'NO_REACHABLE_FRONTIER' and self.mission_state == 'EXPLORE':
            cmd.angular.z = 0.22
            cmd.linear.x = 0.08
            self.cmd_pub.publish(cmd)
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
        except Exception:
            self.cmd_pub.publish(cmd)
            return

        bx = tf.transform.translation.x
        by = tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        dx = self.waypoint.pose.position.x - bx
        dy = self.waypoint.pose.position.y - by

        fwd = math.cos(yaw) * dx + math.sin(yaw) * dy
        left = -math.sin(yaw) * dx + math.cos(yaw) * dy
        heading_err = math.atan2(left, fwd)

        cmd.angular.z = _clamp(self.kp_yaw * heading_err, self.max_yaw_rate)

        # Rotate in place first on sharp (>22 deg) corners so the drone never clips inner walls
        if abs(heading_err) > self.turn_align_rad:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
        else:
            turn_scale = max(0.0, math.cos(heading_err))
            cmd.linear.x = _clamp(self.kp_linear * fwd * turn_scale, self.cruise_speed)
            cmd.linear.y = _clamp(self.kp_linear * left * turn_scale, self.cruise_speed * 0.4)

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
