import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray


class ObstacleDetectionNode(Node):

    def __init__(self):
        super().__init__('obstacle_detection_node')

        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/airmouse/obstacle_info')
        self.declare_parameter('front_stop_distance', 1.05)
        self.declare_parameter('side_clearance_distance', 0.80)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value

        self.front_stop_distance = float(
            self.get_parameter('front_stop_distance').value
        )
        self.side_clearance_distance = float(
            self.get_parameter('side_clearance_distance').value
        )

        self.publisher = self.create_publisher(
            Float32MultiArray,
            self.output_topic,
            10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            self.input_topic,
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Obstacle detection started. '
            f'Subscribing: {self.input_topic}, '
            f'Publishing: {self.output_topic}'
        )

    def scan_callback(self, msg):

        front = []
        left = []
        right = []

        for index, distance in enumerate(msg.ranges):

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            angle = msg.angle_min + index * msg.angle_increment

            # Normalize angle to -pi to +pi
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if -math.pi / 6 <= angle <= math.pi / 6:
                front.append(distance)

            elif math.pi / 6 < angle <= 5 * math.pi / 6:
                left.append(distance)

            elif -5 * math.pi / 6 <= angle < -math.pi / 6:
                right.append(distance)

        front_min = min(front) if front else float('inf')
        left_min = min(left) if left else float('inf')
        right_min = min(right) if right else float('inf')

        output = Float32MultiArray()
        output.data = [
            float(front_min),
            float(left_min),
            float(right_min)
        ]

        self.publisher.publish(output)

        if front_min < self.front_stop_distance:
            self.get_logger().warning('Obstacle detected in front!', throttle_duration_sec=5.0)

        if (left_min < self.side_clearance_distance or
                right_min < self.side_clearance_distance):
            self.get_logger().warning('Side clearance is below safe distance!', throttle_duration_sec=5.0)


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleDetectionNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
