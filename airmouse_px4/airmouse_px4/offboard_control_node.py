#!/usr/bin/env python3
import math
import json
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
        self.declare_parameter('target_altitude_m', 1.0)
        self.declare_parameter('max_horizontal_speed_mps', 0.45)
        self.declare_parameter('max_vertical_speed_mps', 0.50)
        self.declare_parameter('max_yaw_rate_radps', 0.60)
        self.declare_parameter('cmd_timeout_sec', 0.50)
        self.declare_parameter('auto_arm_and_offboard', True)
        self.declare_parameter('arm_delay_sec', 2.0)

        self.rate_hz = float(self.get_parameter('setpoint_rate_hz').value)
        self.target_alt_m = float(self.get_parameter('target_altitude_m').value)
        self.max_xy_mps = float(self.get_parameter('max_horizontal_speed_mps').value)
        self.max_z_mps = float(self.get_parameter('max_vertical_speed_mps').value)
        self.max_yaw_radps = float(self.get_parameter('max_yaw_rate_radps').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.auto_arm = bool(self.get_parameter('auto_arm_and_offboard').value)
        self.arm_delay_sec = max(0.0, float(self.get_parameter('arm_delay_sec').value))

        self.tick_count = 0
        self.yaw_ned = 0.0
        self.odom_ready = False
        self.land_requested = False
        self.mission_state = 'INIT'
        self.px4_connected = False
        self.px4_armed = False
        self.px4_offboard = False
        self.px4_failsafe = False
        self.last_feedback_time = None
        self.offboard_confirmed_time = None
        self.last_arm_command_time = None
        self.last_mode_command_time = None
        self.land_command_time = None
        self.last_land_retry_time = None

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
        self.create_subscription(Twist, '/airmouse/cmd_vel_safe', self.cmd_vel_cb, 10)
        self.create_subscription(Float32, '/airmouse/target_altitude', self.alt_cmd_cb, 10)
        self.create_subscription(Bool, '/airmouse/land_now', self.land_cb, 10)
        self.create_subscription(String, '/airmouse/mission_state', self.mission_state_cb, 10)
        self.create_subscription(String, '/airmouse/px4_state', self.px4_state_cb, 10)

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

    def cmd_vel_cb(self, msg: Twist):
        self.cmd_fwd = _clamp(float(msg.linear.x), self.max_xy_mps)
        self.cmd_left = _clamp(float(msg.linear.y), self.max_xy_mps)
        self.cmd_vz_up = _clamp(float(msg.linear.z), self.max_z_mps)
        self.cmd_yaw_rate = _clamp(float(msg.angular.z), self.max_yaw_radps)
        self.last_cmd_time = self.get_clock().now()

    def alt_cmd_cb(self, msg: Float32):
        self.target_alt_m = max(0.0, min(3.0, float(msg.data)))

    def mission_state_cb(self, msg: String):
        self.mission_state = msg.data

    def px4_state_cb(self, msg: String):
        try:
            state = json.loads(msg.data)
            self.px4_connected = bool(state.get('connected', False))
            self.px4_armed = bool(state.get('armed', False))
            self.px4_offboard = bool(state.get('is_offboard', False))
            self.px4_failsafe = bool(state.get('failsafe', False))
            self.last_feedback_time = self.get_clock().now()
        except (ValueError, TypeError, AttributeError):
            self.px4_connected = False
            self.get_logger().error('Invalid PX4 state feedback message')

    def land_cb(self, msg: Bool):
        if msg.data and not self.land_requested:
            self.land_requested = True
            self.land_command_time = self.get_clock().now()
            self.last_land_retry_time = self.land_command_time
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

        feedback_fresh = (
            self.last_feedback_time is not None
            and (now - self.last_feedback_time).nanoseconds * 1e-9 <= 1.5
        )
        px4_ready = feedback_fresh and self.px4_connected

        # During landing, retry AUTO.LAND while waiting for PX4 feedback.
        # Keep the Offboard stream alive until PX4 confirms it has left Offboard.
        if self.land_requested:
            if px4_ready and not self.px4_offboard:
                return

            if (
                self.last_land_retry_time is None
                or (now - self.last_land_retry_time).nanoseconds * 1e-9 >= 1.0
            ):
                self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.last_land_retry_time = now

        # Publish Offboard heartbeat continuously, including landing handover.
        ob = OffboardControlMode()
        ob.timestamp = now_us
        ob.position = True
        ob.velocity = True
        self.offboard_pub.publish(ob)

        mission_active = self.mission_state in (
            'TAKEOFF', 'EXPLORE', 'RETURN_EXIT'
        )

        # Wait for valid PX4 feedback and a warmed-up setpoint stream.
        if (
            self.auto_arm
            and mission_active
            and not self.land_requested
            and self.odom_ready
            and self.tick_count >= int(self.rate_hz)
            and px4_ready
            and not self.px4_failsafe
        ):
            if not self.px4_offboard:
                self.offboard_confirmed_time = None
                if (
                    self.last_mode_command_time is None
                    or (now - self.last_mode_command_time).nanoseconds * 1e-9 >= 1.0
                ):
                    self._send_vehicle_cmd(
                        VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0
                    )
                    self.last_mode_command_time = now
            else:
                if self.offboard_confirmed_time is None:
                    self.offboard_confirmed_time = now
                    self.get_logger().info(
                        'PX4 confirmed OFFBOARD; waiting before arming'
                    )

                arm_delay_elapsed = (
                    now - self.offboard_confirmed_time
                ).nanoseconds * 1e-9 >= self.arm_delay_sec

                if (
                    not self.px4_armed
                    and arm_delay_elapsed
                    and (
                        self.last_arm_command_time is None
                        or (now - self.last_arm_command_time).nanoseconds * 1e-9 >= 1.0
                    )
                ):
                    self._send_vehicle_cmd(
                        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0
                    )
                    self.last_arm_command_time = now

        # Hold position during landing or whenever the navigation command is stale.
        cmd_fresh = (
            not self.land_requested
            and self.last_cmd_time is not None
            and (now - self.last_cmd_time).nanoseconds * 1e-9 <= self.cmd_timeout_sec
        )
        fwd = self.cmd_fwd if cmd_fresh else 0.0
        left = self.cmd_left if cmd_fresh else 0.0
        yaw_enu = self.cmd_yaw_rate if cmd_fresh else 0.0

        # Body ENU velocity (forward, left) -> world NED (North, East).
        right_body = -left
        vx_ned = fwd * math.cos(self.yaw_ned) - right_body * math.sin(self.yaw_ned)
        vy_ned = fwd * math.sin(self.yaw_ned) + right_body * math.cos(self.yaw_ned)

        sp = TrajectorySetpoint()
        sp.timestamp = now_us
        sp.position = [float('nan'), float('nan'), float(-self.target_alt_m)]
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
