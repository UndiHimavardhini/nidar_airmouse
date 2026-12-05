#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, String
from geometry_msgs.msg import Twist
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
)


def _clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


class OffboardControlNode(Node):
    def __init__(self):
        super().__init__('offboard_control_node')

        self.declare_parameter('setpoint_rate_hz', 20.0)
        self.declare_parameter('target_altitude_m', 1.25)
        self.declare_parameter('max_horizontal_speed_mps', 0.45)
        self.declare_parameter('max_vertical_speed_mps', 0.50)
        self.declare_parameter('max_yaw_rate_radps', 0.60)
        self.declare_parameter('cmd_timeout_sec', 0.50)
        self.declare_parameter('auto_arm_and_offboard', True)

        self.rate_hz = float(self.get_parameter('setpoint_rate_hz').value)
        self.target_alt_m = float(self.get_parameter('target_altitude_m').value)
        self.max_xy_mps = float(self.get_parameter('max_horizontal_speed_mps').value)
        self.max_z_mps = float(self.get_parameter('max_vertical_speed_mps').value)
        self.max_yaw_radps = float(self.get_parameter('max_yaw_rate_radps').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.auto_arm = bool(self.get_parameter('auto_arm_and_offboard').value)

        self.tick_count = 0
        self.yaw_ned = 0.0
        self.odom_ready = False
        self.mission_state = 'INIT'
        self.land_sent = False

        # Desired body-frame ENU velocities: linear.x = forward, linear.y = left, angular.z = yaw left
        self.cmd_fwd = 0.0
        self.cmd_left = 0.0
        self.cmd_vz_up = 0.0
        self.cmd_yaw_rate = 0.0
        self.last_cmd_time = None

        # Subscribers
        self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry', self.odom_cb, qos_profile_sensor_data
        )
        self.create_subscription(String, '/airmouse/mission_state', self.mission_cb, 10)
        self.create_subscription(Twist, '/airmouse/cmd_vel_safe', self.cmd_vel_cb, 10)
        self.create_subscription(Float32, '/airmouse/target_altitude', self.alt_cmd_cb, 10)
        self.create_subscription(Bool, '/airmouse/land_now', self.land_cb, 10)

        # PX4 Publishers
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10
        )

        period = 1.0 / max(self.rate_hz, 5.0)
        self.create_timer(period, self.control_loop)
        self.get_logger().info(
            f'offboard_control_node started at {self.rate_hz:.0f} Hz (target_alt={self.target_alt_m:.2f} m)'
        )

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds // 1000)

    def odom_cb(self, msg: VehicleOdometry):
        qw, qx, qy, qz = [float(v) for v in msg.q]
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        self.yaw_ned = math.atan2(siny, cosy)
        self.odom_ready = True

    def mission_cb(self, msg: String):
        new_state = msg.data.strip().upper()
        if new_state != self.mission_state:
            self.get_logger().info(f'Offboard mission state: {self.mission_state} -> {new_state}')
            self.mission_state = new_state
            if new_state == 'INIT':
                self.land_sent = False

    def cmd_vel_cb(self, msg: Twist):
        self.cmd_fwd = _clamp(float(msg.linear.x), self.max_xy_mps)
        self.cmd_left = _clamp(float(msg.linear.y), self.max_xy_mps)
        self.cmd_vz_up = _clamp(float(msg.linear.z), self.max_z_mps)
        self.cmd_yaw_rate = _clamp(float(msg.angular.z), self.max_yaw_radps)
        self.last_cmd_time = self.get_clock().now()

    def alt_cmd_cb(self, msg: Float32):
        self.target_alt_m = max(0.0, min(3.0, float(msg.data)))

    def land_cb(self, msg: Bool):
        if msg.data and not self.land_sent:
            self.land_sent = True
            self.get_logger().info('Landing requested -> sending PX4 AUTO.LAND command')
            self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def _send_vehicle_cmd(self, command: int, param1: float = 0.0, param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def control_loop(self):
        now = self.get_clock().now()
        now_us = int(now.nanoseconds // 1000)

        # Handle landing states cleanly
        if self.mission_state in ('LAND', 'DONE'):
            if not self.land_sent:
                self.land_sent = True
                self.get_logger().info(f'Mission state {self.mission_state} -> commanding PX4 AUTO.LAND')
                self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            return

        # 1. Stream Offboard heartbeat continuously (position altitude + horizontal velocity)
        ob = OffboardControlMode()
        ob.timestamp = now_us
        ob.position = True
        ob.velocity = True
        self.offboard_pub.publish(ob)

        active_flight = self.mission_state in ('TAKEOFF', 'EXPLORE', 'RETURN_EXIT')

        # 2. Switch to OFFBOARD mode (176, 1, 6) and ARM (400, 1) only after TAKEOFF starts
        if (
            self.auto_arm
            and active_flight
            and self.odom_ready
            and self.tick_count >= int(self.rate_hz)
        ):
            if self.tick_count % int(self.rate_hz) == 0:
                self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

        # 3. Hover in place during TAKEOFF or when velocity commands time out
        cmd_fresh = (
            self.last_cmd_time is not None
            and (now - self.last_cmd_time).nanoseconds * 1e-9 <= self.cmd_timeout_sec
        )
        if self.mission_state in ('EXPLORE', 'RETURN_EXIT') and cmd_fresh:
            fwd = self.cmd_fwd
            left = self.cmd_left
            yaw_enu = self.cmd_yaw_rate
        else:
            fwd = 0.0
            left = 0.0
            yaw_enu = 0.0

        # 4. Convert body ENU velocity (forward, left) -> world NED (North, East)
        right_body = -left
        vx_ned = fwd * math.cos(self.yaw_ned) - right_body * math.sin(self.yaw_ned)
        vy_ned = fwd * math.sin(self.yaw_ned) + right_body * math.cos(self.yaw_ned)

        target_z_ned = -self.target_alt_m if active_flight else 0.0

        sp = TrajectorySetpoint()
        sp.timestamp = now_us
        sp.position = [float('nan'), float('nan'), float(target_z_ned)]
        sp.velocity = [float(vx_ned), float(vy_ned), float('nan')]
        sp.yaw = float('nan')
        sp.yawspeed = float(-yaw_enu)
        self.setpoint_pub.publish(sp)

        self.tick_count += 1


def main(args=None):
    rclpy.init(args=args)
    node = OffboardControlNode()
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
