#!/usr/bin/env python3
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from px4_msgs.msg import BatteryStatus, VehicleControlMode, VehicleStatus


class Px4StateNode(Node):
    def __init__(self):
        super().__init__('px4_state_node')

        self.declare_parameter('low_battery_voltage', 10.5)
        self.declare_parameter('heartbeat_timeout_sec', 2.0)

        self.low_batt_v = float(self.get_parameter('low_battery_voltage').value)
        self.timeout_sec = float(self.get_parameter('heartbeat_timeout_sec').value)

        self.armed = False
        self.nav_state = -1
        self.is_offboard_mode = False
        self.failsafe = False
        self.voltage_v = 0.0
        self.battery_pct = -1.0
        self.last_status_time = None

        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v4', self.status_cb, status_qos
        )
        self.create_subscription(
            VehicleControlMode, '/fmu/out/vehicle_control_mode', self.control_mode_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            BatteryStatus, '/fmu/out/battery_status_v1', self.battery_cb, qos_profile_sensor_data
        )

        self.state_pub = self.create_publisher(String, '/airmouse/px4_state', 10)
        self.armed_pub = self.create_publisher(Bool, '/airmouse/is_armed', 10)
        self.offboard_pub = self.create_publisher(Bool, '/airmouse/is_offboard', 10)
        self.low_batt_pub = self.create_publisher(Bool, '/airmouse/low_battery', 10)

        self.create_timer(0.5, self.publish_summary)
        self.get_logger().info(f'px4_state_node started (low_battery_voltage={self.low_batt_v:.2f} V)')

    def status_cb(self, msg: VehicleStatus):
        self.armed = (int(msg.arming_state) == 2)
        self.nav_state = int(msg.nav_state)
        self.is_offboard_mode = (self.nav_state == 14)
        self.failsafe = bool(msg.failsafe)
        self.last_status_time = self.get_clock().now()

    def control_mode_cb(self, msg: VehicleControlMode):
        self.armed = bool(msg.flag_armed)
        self.is_offboard_mode = bool(msg.flag_control_offboard_enabled)
        if self.is_offboard_mode:
            self.nav_state = 14
        self.last_status_time = self.get_clock().now()

    def battery_cb(self, msg: BatteryStatus):
        if msg.connected:
            self.voltage_v = float(msg.voltage_v)
            self.battery_pct = round(float(msg.remaining) * 100.0, 1)

    def publish_summary(self):
        now = self.get_clock().now()
        connected = (
            self.last_status_time is not None
            and (now - self.last_status_time).nanoseconds * 1e-9 <= self.timeout_sec
        )
        is_offboard = connected and self.is_offboard_mode
        low_batt = (self.voltage_v > 1.0) and (self.voltage_v < self.low_batt_v)

        self.armed_pub.publish(Bool(data=self.armed))
        self.offboard_pub.publish(Bool(data=is_offboard))
        self.low_batt_pub.publish(Bool(data=low_batt))

        payload = {
            'connected': connected,
            'armed': self.armed,
            'nav_state': self.nav_state,
            'is_offboard': is_offboard,
            'failsafe': self.failsafe,
            'voltage_v': round(self.voltage_v, 2),
            'battery_pct': self.battery_pct,
            'low_battery': low_batt,
        }
        self.state_pub.publish(String(data=json.dumps(payload)))

        if low_batt:
            self.get_logger().warn(
                f'LOW BATTERY WARNING: {self.voltage_v:.2f} V < {self.low_batt_v:.2f} V',
                throttle_duration_sec=5.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = Px4StateNode()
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
