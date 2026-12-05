import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
import requests
from std_msgs.msg import String


class GCSBridge(Node):

    def __init__(self):
        super().__init__('gcs_bridge')

        self.declare_parameter(
            'backend_url',
            'https://nidar-airmouse.onrender.com/telemetry'
        )
        self.backend_url = str(self.get_parameter('backend_url').value)

        self.altitude = 0.0
        self.speed = 0.0
        self.battery = 100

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

        self.create_subscription(
            Odometry,
            '/odom',
            self.on_odom,
            qos_profile_sensor_data
        )

        self.create_subscription(
            String,
            '/airmouse/px4_state',
            self.on_px4_state,
            10
        )

        self.timer = self.create_timer(2.0, self.sync_telemetry)

        self.get_logger().info(
            f'NIDAR GCS bridge started -> {self.backend_url}'
        )

    def on_odom(self, msg: Odometry):
        self.altitude = round(max(0.0, float(msg.pose.pose.position.z)), 2)
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self.speed = round(math.hypot(vx, vy), 2)

    def on_px4_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            pct = float(data.get('battery_pct', -1.0))
            if pct >= 0.0:
                self.battery = int(round(pct))
        except (ValueError, TypeError):
            pass

    def publish_status(self, status: str):
        msg = String()
        msg.data = status
        self.status_publisher.publish(msg)

    def sync_telemetry(self):
        payload = {
            'altitude': self.altitude,
            'speed': self.speed,
            'battery': self.battery,
        }
        try:
            post_res = requests.post(
                self.backend_url,
                json=payload,
                timeout=5
            )
            post_res.raise_for_status()

            get_res = requests.get(self.backend_url, timeout=5)
            get_res.raise_for_status()
            telemetry = get_res.json()

            if isinstance(telemetry, dict):
                out = String()
                out.data = json.dumps(telemetry)
                self.telemetry_publisher.publish(out)

            self.publish_status('BACKEND_CONNECTED')

        except (requests.RequestException, ValueError) as error:
            self.publish_status('BACKEND_DISCONNECTED')
            self.get_logger().warning(
                f'GCS telemetry sync failed: {error}',
                throttle_duration_sec=10.0,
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
