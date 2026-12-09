#!/usr/bin/env python3
"""Bridges Gazebo Odometry (/airmouse/gz_odom, pose=ENU, twist=body FLU) into PX4 EKF2 (NED)."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry


def _enu_rot_matrix(qx: float, qy: float, qz: float, qw: float):
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    return (r00, r01, r02, r10, r11, r12, r20, r21, r22)


def _rot_to_ned_quat(r):
    r00, r01, r02, r10, r11, r12, r20, r21, r22 = r
    m00, m01, m02 = r10, -r11, -r12
    m10, m11, m12 = r00, -r01, -r02
    m20, m21, m22 = -r20, r21, r22

    trace = m00 + m11 + m22
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (m21 - m12) * s
        y = (m02 - m20) * s
        z = (m10 - m01) * s
    elif m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    return [float(w), float(x), float(y), float(z)]


class GzVioBridgeNode(Node):
    def __init__(self):
        super().__init__('gz_vio_bridge_node')
        self.pub = self.create_publisher(
            VehicleOdometry, '/fmu/in/vehicle_visual_odometry', 10
        )
        self.create_subscription(
            Odometry, '/airmouse/gz_odom', self.on_odom, qos_profile_sensor_data
        )
        self.get_logger().info('Bridging /airmouse/gz_odom -> /fmu/in/vehicle_visual_odometry (NED)')

    def on_odom(self, msg: Odometry):
        now_us = int(self.get_clock().now().nanoseconds // 1000)
        q = msg.pose.pose.orientation
        r = _enu_rot_matrix(float(q.x), float(q.y), float(q.z), float(q.w))
        r00, r01, r02, r10, r11, r12, r20, r21, r22 = r

        vx_flu = float(msg.twist.twist.linear.x)
        vy_flu = float(msg.twist.twist.linear.y)
        vz_flu = float(msg.twist.twist.linear.z)
        vx_enu = r00 * vx_flu + r01 * vy_flu + r02 * vz_flu
        vy_enu = r10 * vx_flu + r11 * vy_flu + r12 * vz_flu
        vz_enu = r20 * vx_flu + r21 * vy_flu + r22 * vz_flu

        out = VehicleOdometry()
        out.timestamp = now_us
        out.timestamp_sample = now_us
        out.pose_frame = VehicleOdometry.POSE_FRAME_NED
        out.position = [
            float(msg.pose.pose.position.y),
            float(msg.pose.pose.position.x),
            float(-msg.pose.pose.position.z),
        ]
        out.q = _rot_to_ned_quat(r)
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        out.velocity = [float(vy_enu), float(vx_enu), float(-vz_enu)]
        out.angular_velocity = [
            float(msg.twist.twist.angular.x),
            float(-msg.twist.twist.angular.y),
            float(-msg.twist.twist.angular.z),
        ]
        out.position_variance = [0.01, 0.01, 0.01]
        out.orientation_variance = [0.01, 0.01, 0.01]
        out.velocity_variance = [0.02, 0.02, 0.02]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GzVioBridgeNode()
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
