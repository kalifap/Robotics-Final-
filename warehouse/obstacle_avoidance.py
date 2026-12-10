#!/usr/bin/env python3
"""Simple reactive obstacle avoidance for TurtleBot3 in Gazebo (ROS 2).

Subscribes to /scan (LaserScan) and publishes /cmd_vel (Twist).
Logic:
  - Path clear in front      -> drive forward
  - Obstacle in front        -> stop and turn toward the more open side
  - Obstacle very close      -> back up slightly while turning
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class ObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')

        # Tunable parameters (override with --ros-args -p name:=value)
        self.declare_parameter('forward_speed', 0.15)   # m/s (burger max 0.22)
        self.declare_parameter('turn_speed', 0.8)       # rad/s
        self.declare_parameter('stop_distance', 0.50)   # m, start turning
        self.declare_parameter('danger_distance', 0.25) # m, back up
        self.declare_parameter('front_angle_deg', 30.0) # +/- degrees counted as "front"

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # Gazebo's LiDAR publishes with sensor-data (best-effort) QoS.
        # A default (reliable) subscriber will silently receive nothing.
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)

        self.turn_dir = 1.0  # remembered so we don't flip-flop while turning
        self.get_logger().info('Obstacle avoidance node started, waiting for /scan...')

    @staticmethod
    def sector_min(ranges, start_deg, end_deg, angle_min, angle_inc, range_min, range_max):
        """Smallest valid range between two angles (degrees, 0 = straight ahead, CCW positive)."""
        n = len(ranges)
        vals = []
        a = start_deg
        while a <= end_deg:
            idx = int(round((math.radians(a) - angle_min) / angle_inc)) % n
            r = ranges[idx]
            if math.isfinite(r) and range_min <= r <= range_max:
                vals.append(r)
            a += 1.0
        # No valid reading in a sector means nothing detected -> treat as far away
        return min(vals) if vals else range_max

    def scan_callback(self, msg: LaserScan):
        forward_speed = self.get_parameter('forward_speed').value
        turn_speed = self.get_parameter('turn_speed').value
        stop_dist = self.get_parameter('stop_distance').value
        danger_dist = self.get_parameter('danger_distance').value
        front = self.get_parameter('front_angle_deg').value

        args = (msg.ranges, )
        kw = dict(angle_min=msg.angle_min, angle_inc=msg.angle_increment,
                  range_min=msg.range_min, range_max=msg.range_max)

        front_d = self.sector_min(*args, -front, front, **kw)
        left_d = self.sector_min(*args, 30, 90, **kw)
        right_d = self.sector_min(*args, -90, -30, **kw)

        cmd = Twist()
        if front_d < danger_dist:
            # Too close: back up while turning away
            cmd.linear.x = -0.05
            cmd.angular.z = self.turn_dir * turn_speed
        elif front_d < stop_dist:
            # Blocked ahead: pick the more open side once, then keep turning that way
            if self.turn_dir == 0.0 or True:
                self.turn_dir = 1.0 if left_d > right_d else -1.0
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_dir * turn_speed
        else:
            cmd.linear.x = forward_speed
            # Gentle steer away from close walls/shelves on either side
            if left_d < 0.35:
                cmd.angular.z = -0.3
            elif right_d < 0.35:
                cmd.angular.z = 0.3

        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
