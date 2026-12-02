
#!/usr/bin/env python3

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Int32


class SurvivorDetectionNode(Node):

    def __init__(self):
        super().__init__('survivor_detection_node')

        self.declare_parameter(
            'input_topic', '/airmouse/camera/image')
        self.declare_parameter(
            'count_topic', '/airmouse/survivor_count')
        self.declare_parameter('min_contour_area', 150.0)
        self.declare_parameter('match_distance', 100.0)
        self.declare_parameter('track_timeout', 2.0)

        self.input_topic = self.get_parameter(
            'input_topic').value
        self.count_topic = self.get_parameter(
            'count_topic').value
        self.min_area = float(self.get_parameter(
            'min_contour_area').value)
        self.match_distance = float(self.get_parameter(
            'match_distance').value)
        self.track_timeout = float(self.get_parameter(
            'track_timeout').value)

        self.bridge = CvBridge()

        self.publisher = self.create_publisher(
            Int32,
            self.count_topic,
            10
        )

        self.subscription = self.create_subscription(
            Image,
            self.input_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        # Tracks detections between consecutive frames.
        self.tracks = {}
        self.next_track_id = 0
        self.survivor_count = 0

        self.get_logger().info(
            f'Survivor detection started. Input: {self.input_topic}')
        self.get_logger().info(
            f'Publishing count on: {self.count_topic}')

    def detect_red_survivors(self, image):

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Red colour appears at both ends of the HSV hue range.
        lower_red_1 = (0, 100, 80)
        upper_red_1 = (10, 255, 255)

        lower_red_2 = (170, 100, 80)
        upper_red_2 = (180, 255, 255)

        mask_1 = cv2.inRange(
            hsv, lower_red_1, upper_red_1)
        mask_2 = cv2.inRange(
            hsv, lower_red_2, upper_red_2)

        mask = cv2.bitwise_or(mask_1, mask_2)

        # Remove small noise.
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (5, 5))

        mask = cv2.morphologyEx(
            mask, cv2.MORPH_OPEN, kernel)

        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        detections = []

        for contour in contours:

            area = cv2.contourArea(contour)

            if area < self.min_area:
                continue

            x, y, width, height = cv2.boundingRect(contour)

            if width == 0 or height == 0:
                continue

            center_x = x + width // 2
            center_y = y + height // 2

            detections.append(
                (center_x, center_y)
            )

        return detections

    def update_tracks(self, detections):

        now = self.get_clock().now().nanoseconds / 1e9

        # Remove old tracks from matching.
        expired_ids = [
            track_id
            for track_id, track in self.tracks.items()
            if now - track['time'] > self.track_timeout
        ]

        for track_id in expired_ids:
            del self.tracks[track_id]

        unmatched_detections = list(detections)

        # Match new detections to existing tracks.
        for track in self.tracks.values():

            if not unmatched_detections:
                break

            old_x, old_y = track['center']

            nearest = min(
                unmatched_detections,
                key=lambda point:
                    (point[0] - old_x) ** 2 +
                    (point[1] - old_y) ** 2
            )

            distance_squared = (
                (nearest[0] - old_x) ** 2 +
                (nearest[1] - old_y) ** 2
            )

            if distance_squared <= self.match_distance ** 2:
                track['center'] = nearest
                track['time'] = now
                unmatched_detections.remove(nearest)

        # Every unmatched detection starts a new track.
        for point in unmatched_detections:

            self.tracks[self.next_track_id] = {
                'center': point,
                'time': now
            }

            self.next_track_id += 1
            self.survivor_count += 1

        # Publish cumulative detections.
        count_msg = Int32()
        count_msg.data = self.survivor_count
        self.publisher.publish(count_msg)

    def image_callback(self, msg):

        try:
            image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            detections = self.detect_red_survivors(image)
            self.update_tracks(detections)

        except Exception as error:
            self.get_logger().error(
                f'Image processing failed: {error}')


def main(args=None):

    rclpy.init(args=args)
    node = None

    try:
        node = SurvivorDetectionNode()
        rclpy.spin(node)

    except (KeyboardInterrupt, RuntimeError, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'Survivor detection error: {error}')

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
