import math
from collections import deque
from statistics import median

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class RangefinderNode(Node):

    def __init__(self):
        super().__init__('rangefinder_node')

        # Parameters
        self.declare_parameter(
            'input_topic', '/airmouse/rangefinder')
        self.declare_parameter(
            'output_topic', '/airmouse/altitude_est')
        self.declare_parameter('sensor_min_range', 0.05)
        self.declare_parameter('sensor_max_range', 8.0)
        self.declare_parameter('filter_window_size', 5)

        self.input_topic = self.get_parameter(
            'input_topic').value
        self.output_topic = self.get_parameter(
            'output_topic').value
        self.min_range = float(self.get_parameter(
            'sensor_min_range').value)
        self.max_range = float(self.get_parameter(
            'sensor_max_range').value)
        self.window_size = int(self.get_parameter(
            'filter_window_size').value)

        if self.window_size < 1:
            raise ValueError('filter_window_size must be at least 1')

        self.readings = deque(maxlen=self.window_size)

        # Publisher
        self.publisher = self.create_publisher(
            Float32,
            self.output_topic,
            10
        )

        # Subscriber
        self.subscription = self.create_subscription(
            LaserScan,
            self.input_topic,
            self.rangefinder_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Rangefinder node started. '
            f'Subscribing: {self.input_topic}, '
            f'Publishing: {self.output_topic}'
        )

    def rangefinder_callback(self, msg):

        # The downward sensor produces a single range reading.
        if not msg.ranges:
            self.get_logger().warning(
                'Received an empty range measurement.')
            return

        distance = float(msg.ranges[0])

        # Reject invalid readings.
        if not math.isfinite(distance):
            return

        if distance < self.min_range or distance > self.max_range:
            return

        # Store valid readings for median filtering.
        self.readings.append(distance)

        filtered_distance = median(self.readings)

        # Publish filtered distance.
        output_msg = Float32()
        output_msg.data = float(filtered_distance)

        self.publisher.publish(output_msg)

    def destroy_node(self):
        self.get_logger().info('Rangefinder node stopped.')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = RangefinderNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
