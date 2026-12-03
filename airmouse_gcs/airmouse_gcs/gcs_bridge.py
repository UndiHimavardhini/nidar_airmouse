import json

import rclpy
from rclpy.node import Node
import requests
from std_msgs.msg import String


# Local FastAPI backend for initial integration testing
BACKEND_URL = 'https://nidar-airmouse.onrender.com/telemetry'


class GCSBridge(Node):

    def __init__(self):
        super().__init__('gcs_bridge')

        self.telemetry_publisher = self.create_publisher(
            String,
            '/airmouse/gcs/telemetry',
            10
        )

        self.status_publisher = self.create_publisher(
            String,
            '/airmouse/gcs/backend_status',
            10
        )

        self.telemetry_subscription = self.create_subscription(
            String,
            '/airmouse/px4/telemetry',
            self.send_telemetry,
            10
        )

        self.timer = self.create_timer(2.0, self.fetch_telemetry)

        self.get_logger().info(
            'NIDAR GCS bridge started. Connecting to local FastAPI backend.'
        )

    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status_publisher.publish(msg)

    def fetch_telemetry(self):
        try:
            response = requests.get(BACKEND_URL, timeout=5)
            response.raise_for_status()

            telemetry = response.json()

            if not isinstance(telemetry, dict):
                raise ValueError('Unexpected telemetry response format')

            telemetry_msg = String()
            telemetry_msg.data = json.dumps(telemetry)
            self.telemetry_publisher.publish(telemetry_msg)

            self.publish_status('BACKEND_CONNECTED')

        except (requests.RequestException, ValueError) as error:
            self.publish_status('BACKEND_DISCONNECTED')
            self.get_logger().warning(
                f'Backend request failed: {error}'
            )

    def send_telemetry(self, msg):
        try:
            telemetry = json.loads(msg.data)

            if not isinstance(telemetry, dict):
                raise ValueError('Telemetry must be a JSON object')

            response = requests.post(
                BACKEND_URL,
                json=telemetry,
                timeout=5
            )
            response.raise_for_status()

            self.publish_status('BACKEND_CONNECTED')
            self.get_logger().info(
                'ROS 2 telemetry successfully sent to backend.'
            )

        except (requests.RequestException, ValueError) as error:
            self.publish_status('BACKEND_DISCONNECTED')
            self.get_logger().warning(
                f'Telemetry upload failed: {error}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = GCSBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
