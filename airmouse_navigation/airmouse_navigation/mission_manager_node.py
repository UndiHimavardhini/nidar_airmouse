#!/usr/bin/env python3
"""Mission state machine:
INIT -> TAKEOFF -> EXPLORE -> RETURN_EXIT -> LAND -> DONE

It publishes the current state so the other nodes know what to do.
It sends velocity ONLY during TAKEOFF and LAND; the path planner sends
velocity during EXPLORE and RETURN_EXIT.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Int32, String


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager_node')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.takeoff_height = p('takeoff_height', 1.2)
        self.climb_speed = p('climb_speed', 0.3)
        self.land_speed = p('land_speed', 0.25)
        self.survivor_target = p('survivor_target', 6)
        self.explore_limit = p('explore_time_limit', 600.0)
        self.takeoff_limit = p('takeoff_time_limit', 15.0)
        self.return_limit = p('return_time_limit', 180.0)
        self.land_limit = p('land_time_limit', 20.0)
        self.home_radius = p('home_radius', 0.4)
        self.timeout = p('odom_timeout', 1.0)

        self.state = 'INIT'
        self.state_since = None
        self.position = None  # (x, y, z), z is UP
        self.home = None
        self.odom_time = None
        self.start = False
        self.abort = False
        self.low_battery = False
        self.survivors = 0

        self.create_subscription(
            Odometry, p('odom_topic', '/odom'),
            self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/airmouse/start', self.on_start, 10)
        self.create_subscription(Bool, '/airmouse/abort', self.on_abort, 10)
        self.create_subscription(Bool, '/airmouse/low_battery', self.on_battery, 10)
        self.create_subscription(Int32, '/airmouse/survivor_count', self.on_survivors, 10)

        self.state_pub = self.create_publisher(String, '/airmouse/mission_state', 10)
        self.cmd_pub = self.create_publisher(
            Twist, p('cmd_topic', '/airmouse/cmd_vel_nav'), 10)
        self.target_alt_pub = self.create_publisher(
            Float32, '/airmouse/target_altitude', 10)
        self.land_pub = self.create_publisher(
            Bool, '/airmouse/land_now', 10)
        self.land_timeout_warned = False

        self.create_timer(0.1, self.step)  # 10 times per second
        self.get_logger().info('Mission manager started: waiting in INIT')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_odom(self, msg):
        pos = msg.pose.pose.position
        self.position = (pos.x, pos.y, pos.z)
        self.odom_time = self.now()

    def on_start(self, msg):
        # Only accepted while waiting, so an early or repeated press is harmless
        if self.state == 'INIT' and msg.data:
            self.start = True

    def on_abort(self, msg):
        self.abort = self.abort or msg.data

    def on_battery(self, msg):
        self.low_battery = self.low_battery or msg.data

    def on_survivors(self, msg):
        self.survivors = msg.data

    def change(self, new_state, reason):
        self.get_logger().info(f'{self.state} -> {new_state} ({reason})')
        self.state = new_state
        self.state_since = self.now()

    def step(self):
        if self.state_since is None:
            self.state_since = self.now()
        elapsed = self.now() - self.state_since
        odom_ok = self.odom_time is not None and self.now() - self.odom_time <= self.timeout
        flying = self.state in ('TAKEOFF', 'EXPLORE', 'RETURN_EXIT')
        height = self.position[2] - self.home[2] if self.home else 0.0

        # Emergencies are checked first
        if flying and self.abort:
            self.change('LAND', 'abort requested')
        elif flying and not odom_ok:
            self.change('LAND', 'position data lost')

        elif self.state == 'INIT':
            if self.start and odom_ok and not self.low_battery and not self.abort:
                self.home = self.position
                self.change('TAKEOFF', 'start received')
            elif self.start:
                self.get_logger().warn(
                    'Cannot start: need odometry, good battery, no abort')
                self.start = False

        elif self.state == 'TAKEOFF':
            if self.low_battery:
                self.change('LAND', 'low battery')
            elif height >= self.takeoff_height - 0.1:
                self.change('EXPLORE', 'reached height')
            elif elapsed > self.takeoff_limit:
                self.change('LAND', 'takeoff took too long')

        elif self.state == 'EXPLORE':
            if self.low_battery:
                self.change('RETURN_EXIT', 'low battery')
            elif self.survivors >= self.survivor_target:
                self.change('RETURN_EXIT', 'all survivors found')
            elif elapsed > self.explore_limit:
                self.change('RETURN_EXIT', 'time limit')

        elif self.state == 'RETURN_EXIT':
            away = math.dist(self.position[:2], self.home[:2])
            if away <= self.home_radius:
                self.change('LAND', 'back at launch pad')
            elif elapsed > self.return_limit:
                self.change('LAND', 'return took too long')

        elif self.state == 'LAND':
            if odom_ok and height <= 0.15:
                self.change('DONE', 'on the ground')
            elif elapsed > self.land_limit and not self.land_timeout_warned:
                self.get_logger().error(
                    'Landing timeout: remaining in LAND until ground contact is confirmed')
                self.land_timeout_warned = True

        self.publish()

    def publish(self):
        self.state_pub.publish(String(data=self.state))

        if self.state == 'TAKEOFF' and self.home is not None:
            target = Float32()
            target.data = float(self.home[2] + self.takeoff_height)
            self.target_alt_pub.publish(target)

        if self.state == 'LAND':
            self.land_pub.publish(Bool(data=True))

        if self.state in ('INIT', 'TAKEOFF', 'LAND', 'DONE'):
            self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
