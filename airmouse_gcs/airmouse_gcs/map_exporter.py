import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from pathlib import Path


class MapExporter(Node):
    def __init__(self):
        super().__init__('map_exporter')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter(
            'output_dir', str(Path.home() / 'nidar_maps')
        )
        self.declare_parameter('save_interval_sec', 2.0)

        self.map_topic = self.get_parameter('map_topic').value
        self.output_dir = Path(
            self.get_parameter('output_dir').value
        ).expanduser()

        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.latest_map = None

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.subscription = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            map_qos
        )

        self.timer = self.create_timer(
            float(self.get_parameter('save_interval_sec').value),
            self.save_map
        )

        self.get_logger().info(
            f'Map exporter listening on {self.map_topic}'
        )

    def map_callback(self, msg):
        self.latest_map = msg

    def save_map(self):
        if self.latest_map is None:
            return

        msg = self.latest_map
        width = msg.info.width
        height = msg.info.height

        if width == 0 or height == 0:
            return

        if len(msg.data) != width * height:
            self.get_logger().warning('Invalid occupancy grid')
            return

        pixels = bytearray()

        for y in range(height - 1, -1, -1):
            for x in range(width):
                value = msg.data[y * width + x]

                if value < 0:
                    pixels.append(205)  # Unknown
                elif value >= 65:
                    pixels.append(0)    # Occupied
                else:
                    pixels.append(254)  # Free

        pgm_path = self.output_dir / 'map.pgm'
        yaml_path = self.output_dir / 'map.yaml'

        with pgm_path.open('wb') as file:
            file.write(
                f'P5\n{width} {height}\n255\n'.encode('ascii')
            )
            file.write(pixels)

        origin = msg.info.origin

        yaml_text = (
            'image: map.pgm\n'
            'mode: trinary\n'
            f'resolution: {msg.info.resolution}\n'
            f'origin: [{origin.position.x}, '
            f'{origin.position.y}, 0.0]\n'
            'negate: 0\n'
            'occupied_thresh: 0.65\n'
            'free_thresh: 0.196\n'
        )

        yaml_path.write_text(yaml_text, encoding='utf-8')


def main(args=None):
    rclpy.init(args=args)
    node = MapExporter()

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
