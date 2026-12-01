
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32, Float32MultiArray


class ObstacleFusionNode(Node):

    def __init__(self):
        super().__init__('obstacle_fusion_node')

        self.obstacle_data = None
        self.altitude_data = None

        self.declare_parameter(
            'obstacle_input_topic', '/airmouse/obstacle_info'
        )
        self.declare_parameter(
            'altitude_input_topic', '/airmouse/altitude_est'
        )
        self.declare_parameter(
            'output_topic', '/airmouse/fused_perception'
        )

        obstacle_topic = self.get_parameter(
            'obstacle_input_topic'
        ).value

        altitude_topic = self.get_parameter(
            'altitude_input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.publisher = self.create_publisher(
            Float32MultiArray, output_topic, 10
        )

        self.obstacle_subscriber = self.create_subscription(
            Float32MultiArray,
            obstacle_topic,
            self.obstacle_callback,
            10
        )

        self.altitude_subscriber = self.create_subscription(
            Float32,
            altitude_topic,
            self.altitude_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Obstacle fusion node started.')

    def obstacle_callback(self, msg):
        self.obstacle_data = list(msg.data)
        self.publish_fused_data()

    def altitude_callback(self, msg):
        if math.isfinite(msg.data) and msg.data >= 0.0:
            self.altitude_data = msg.data
            self.publish_fused_data()

    def publish_fused_data(self):
        if self.obstacle_data is None or self.altitude_data is None:
            return

        fused_msg = Float32MultiArray()
        fused_msg.data = self.obstacle_data + [self.altitude_data]

        self.publisher.publish(fused_msg)


def main(args=None):
    rclpy.init(args=args)

    node = ObstacleFusionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
