#!/usr/bin/env python3
import json
import math
import cv2
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformListener


class SurvivorDetectionNode(Node):
    def __init__(self):
        super().__init__('survivor_detection_node')
        self.declare_parameter('input_topic', '/airmouse/camera/image')
        self.declare_parameter('count_topic', '/airmouse/survivor_count')
        self.declare_parameter('min_contour_area', 180.0)
        self.declare_parameter('match_distance', 110.0)
        self.declare_parameter('track_timeout', 2.5)
        self.declare_parameter('confirm_frames', 3)

        self.input_topic = self.get_parameter('input_topic').value
        self.count_topic = self.get_parameter('count_topic').value
        self.min_area = float(self.get_parameter('min_contour_area').value)
        self.match_distance = float(self.get_parameter('match_distance').value)
        self.track_timeout = float(self.get_parameter('track_timeout').value)
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publisher = self.create_publisher(Int32, self.count_topic, 10)
        self.tags_pub = self.create_publisher(String, '/airmouse/survivors', 10)
        self.subscription = self.create_subscription(
            Image, self.input_topic, self.image_callback, qos_profile_sensor_data
        )

        self.tracks = {}
        self.next_track_id = 0
        self.tagged_survivors = []
        self.get_logger().info('Survivor detection started (1m x 1m deduplicated grid tagging active)')

    def _get_map_pose(self, stamp_msg):
        try:
            stamp = Time.from_msg(stamp_msg)
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', stamp, timeout=Duration(seconds=0.2)
            )
        except Exception:
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            except Exception:
                return None
        x = float(tf.transform.translation.x)
        y = float(tf.transform.translation.y)
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return x, y, yaw

    def _record_survivor(self, stamp_msg):
        pose = self._get_map_pose(stamp_msg)
        if pose is None:
            return
        bx, by, yaw = pose
        sx = bx + 1.0 * math.cos(yaw)
        sy = by + 1.0 * math.sin(yaw)
        gx, gy = int(math.floor(sx)), int(math.floor(sy))

        for s in self.tagged_survivors:
            same_cell = (s['grid'][0] == gx and s['grid'][1] == gy)
            near_world = math.hypot(s['world'][0] - sx, s['world'][1] - sy) < 2.0
            if same_cell or near_world:
                return
        if len(self.tagged_survivors) >= 6:
            return

        entry = {
            'id': len(self.tagged_survivors) + 1,
            'grid': [gx, gy],
            'world': [round(sx, 2), round(sy, 2)],
        }
        self.tagged_survivors.append(entry)
        self.get_logger().info(
            f"Survivor #{entry['id']} tagged at 1m grid ({gx}, {gy}) world=({sx:.2f}, {sy:.2f})"
        )

    def detect_red_survivors(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask_1 = cv2.inRange(hsv, (0, 110, 90), (10, 255, 255))
        mask_2 = cv2.inRange(hsv, (170, 110, 90), (180, 255, 255))
        mask = cv2.bitwise_or(mask_1, mask_2)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detections = []
        for contour in contours:
            if cv2.contourArea(contour) < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if w > 0 and h > 0:
                detections.append((x + w // 2, y + h // 2))
        return detections

    def update_tracks(self, detections, stamp_msg):
        now = self.get_clock().now().nanoseconds / 1e9
        expired = [tid for tid, t in self.tracks.items() if now - t['time'] > self.track_timeout]
        for tid in expired:
            del self.tracks[tid]

        unmatched = list(detections)
        for track in self.tracks.values():
            if not unmatched:
                break
            ox, oy = track['center']
            nearest = min(unmatched, key=lambda pt: (pt[0] - ox) ** 2 + (pt[1] - oy) ** 2)
            if (nearest[0] - ox) ** 2 + (nearest[1] - oy) ** 2 <= self.match_distance ** 2:
                track['center'] = nearest
                track['time'] = now
                track['hits'] += 1
                if track['hits'] >= self.confirm_frames and not track['recorded']:
                    track['recorded'] = True
                    self._record_survivor(stamp_msg)
                unmatched.remove(nearest)

        for pt in unmatched:
            self.tracks[self.next_track_id] = {
                'center': pt,
                'time': now,
                'hits': 1,
                'recorded': False,
            }
            self.next_track_id += 1
            if self.confirm_frames <= 1:
                self.tracks[self.next_track_id - 1]['recorded'] = True
                self._record_survivor(stamp_msg)

        self.publisher.publish(Int32(data=len(self.tagged_survivors)))
        self.tags_pub.publish(String(data=json.dumps(self.tagged_survivors)))

    def image_callback(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.update_tracks(self.detect_red_survivors(image), msg.header.stamp)
        except Exception as error:
            self.get_logger().error(f'Image processing failed: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = SurvivorDetectionNode()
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
