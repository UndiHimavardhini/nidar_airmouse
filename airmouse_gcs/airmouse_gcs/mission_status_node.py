import json

import requests
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MissionStatusNode(Node):

    def __init__(self):
        super().__init__('mission_status_node')

        self.declare_parameter(
            'backend_url',
            'https://nidar-airmouse.onrender.com/mission'
        )

        self.backend_url = self.get_parameter(
            'backend_url'
        ).value

        self.subscription = self.create_subscription(
            String,
            '/airmouse/mission/status',
            self.mission_callback,
            10
        )

        self.get_logger().info(
            'Mission status node listening on /airmouse/mission/status'
        )

    def mission_callback(self, msg):
        try:
            mission_data = json.loads(msg.data)

            required = ['status', 'progress', 'survivors']
            if not all(key in mission_data for key in required):
                self.get_logger().error(
                    'Message must contain status, progress and survivors'
                )
                return

            response = requests.post(
                self.backend_url,
                json={
                    'status': str(mission_data['status']),
                    'progress': float(mission_data['progress']),
                    'survivors': int(mission_data['survivors'])
                },
                timeout=5
            )

            response.raise_for_status()

            self.get_logger().info(
                f"Mission update sent: {mission_data['status']}"
            )

        except (ValueError, TypeError, KeyError) as error:
            self.get_logger().error(
                f'Invalid mission data: {error}'
            )
        except requests.RequestException as error:
            self.get_logger().error(
                f'Backend request failed: {error}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = MissionStatusNode()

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
