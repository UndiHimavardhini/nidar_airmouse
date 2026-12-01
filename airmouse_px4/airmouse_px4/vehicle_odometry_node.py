#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from px4_msgs.msg import VehicleOdometry


class VehicleOdometryNode(Node):
    def __init__(self):
        super().__init__('vehicle_odometry_node')

        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('publish_tf', True)

        self.odom_frame = str(self.get_parameter('odom_frame_id').value)
        self.base_frame = str(self.get_parameter('base_frame_id').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.alt_pub = self.create_publisher(Float32, '/airmouse/altitude_est', 10)

        self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_cb,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'vehicle_odometry_node started ({self.odom_frame} -> {self.base_frame}, publish_tf={self.publish_tf})'
        )

    def odom_cb(self, msg: VehicleOdometry):
        now_msg = self.get_clock().now().to_msg()

        # PX4 NED position & velocity -> ROS 2 ENU
        ned_x, ned_y, ned_z = float(msg.position[0]), float(msg.position[1]), float(msg.position[2])
        vn, ve, vd = float(msg.velocity[0]), float(msg.velocity[1]), float(msg.velocity[2])

        enu_x = ned_y
        enu_y = ned_x
        enu_z = -ned_z

        # PX4 quaternion [w, x, y, z] in NED -> ENU yaw quaternion [0, 0, sin(yaw/2), cos(yaw/2)]
        qw, qx, qy, qz = [float(v) for v in msg.q]
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw_ned = math.atan2(siny, cosy)
        yaw_enu = math.atan2(math.cos(yaw_ned), math.sin(yaw_ned))

        qz_enu = math.sin(yaw_enu / 2.0)
        qw_enu = math.cos(yaw_enu / 2.0)

        # Publish /odom in ENU
        odom = Odometry()
        odom.header.stamp = now_msg
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = enu_x
        odom.pose.pose.position.y = enu_y
        odom.pose.pose.position.z = enu_z
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz_enu
        odom.pose.pose.orientation.w = qw_enu

        # Body-frame twist in ENU (x = forward, y = left, z = up)
        vx_enu_world = ve
        vy_enu_world = vn
        odom.twist.twist.linear.x = vx_enu_world * math.cos(yaw_enu) + vy_enu_world * math.sin(yaw_enu)
        odom.twist.twist.linear.y = -vx_enu_world * math.sin(yaw_enu) + vy_enu_world * math.cos(yaw_enu)
        odom.twist.twist.linear.z = -vd
        odom.twist.twist.angular.z = -float(msg.angular_velocity[2])
        self.odom_pub.publish(odom)

        # Publish clean ENU altitude estimate
        self.alt_pub.publish(Float32(data=float(enu_z)))

        # Broadcast odom -> base_link TF
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = now_msg
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = enu_x
            t.transform.translation.y = enu_y
            t.transform.translation.z = enu_z
            t.transform.rotation.x = 0.0
            t.transform.rotation.y = 0.0
            t.transform.rotation.z = qz_enu
            t.transform.rotation.w = qw_enu
            self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleOdometryNode()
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
