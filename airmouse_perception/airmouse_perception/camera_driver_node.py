#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image


class CameraDriverNode(Node):

    def __init__(self):
        super().__init__('camera_driver_node')

        # Gazebo camera parameters
        self.declare_parameter(
            'input_topic', '/airmouse/camera/image_raw')
        self.declare_parameter(
            'output_topic', '/airmouse/camera/image')
        self.declare_parameter(
            'frame_id', 'camera_link')

        self.input_topic = self.get_parameter(
            'input_topic').value
        self.output_topic = self.get_parameter(
            'output_topic').value
        self.frame_id = self.get_parameter(
            'frame_id').value

        if self.input_topic == self.output_topic:
            raise ValueError(
                'Camera input and output topics must be different')

        # Publisher: image for perception nodes
        self.publisher = self.create_publisher(
            Image,
            self.output_topic,
            qos_profile_sensor_data
        )

        # Subscriber: image from Gazebo bridge
        self.subscription = self.create_subscription(
            Image,
            self.input_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.frame_count = 0

        self.get_logger().info(
            f'Gazebo camera input: {self.input_topic}')
        self.get_logger().info(
            f'Camera image output: {self.output_topic}')

    def image_callback(self, msg):

        # Forward the Gazebo image without changing its pixels.
        output_msg = Image()
        output_msg.header = msg.header

        if not output_msg.header.frame_id:
            output_msg.header.frame_id = self.frame_id

        output_msg.height = msg.height
        output_msg.width = msg.width
        output_msg.encoding = msg.encoding
        output_msg.is_bigendian = msg.is_bigendian
        output_msg.step = msg.step
        output_msg.data = msg.data

        self.publisher.publish(output_msg)

        self.frame_count += 1

        if self.frame_count == 1:
            self.get_logger().info(
                f'First camera image received: '
                f'{msg.width}x{msg.height}, '
                f'encoding={msg.encoding}')

    def destroy_node(self):
        self.get_logger().info('Gazebo camera driver stopped.')
        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)
    node = None

    try:
        node = CameraDriverNode()
        rclpy.spin(node)

    except (KeyboardInterrupt, RuntimeError, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'Camera driver error: {error}')

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
