#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class ObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.declare_parameter('forward_speed', 0.15)
        self.declare_parameter('turn_speed', 0.8)
        self.declare_parameter('stop_distance', 0.50)
        self.declare_parameter('danger_distance', 0.25)
        self.declare_parameter('front_angle_deg', 30.0)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)

        self.turn_dir = 0.0
        self.get_logger().info('Obstacle avoidance node started, waiting for /scan...')

    @staticmethod
    def sector_min(ranges, start_deg, end_deg, angle_min, angle_inc, range_min, range_max):
        n = len(ranges)
        vals = []
        a = start_deg
        while a <= end_deg:
            idx = int(round((math.radians(a) - angle_min) / angle_inc)) % n
            r = ranges[idx]
            if math.isfinite(r) and range_min <= r <= range_max:
                vals.append(r)
            a += 1.0
        return min(vals) if vals else range_max

    def scan_callback(self, msg: LaserScan):
        forward_speed = self.get_parameter('forward_speed').value
        turn_speed = self.get_parameter('turn_speed').value
        stop_dist = self.get_parameter('stop_distance').value
        danger_dist = self.get_parameter('danger_distance').value
        front = self.get_parameter('front_angle_deg').value

        args = (msg.ranges,)
        kw = dict(
            angle_min=msg.angle_min,
            angle_inc=msg.angle_increment,
            range_min=msg.range_min,
            range_max=msg.range_max,
        )

        front_d = self.sector_min(*args, -front, front, **kw)
        left_d = self.sector_min(*args, 30, 90, **kw)
        right_d = self.sector_min(*args, -90, -30, **kw)

        if front_d >= stop_dist:
            self.turn_dir = 0.0

        cmd = Twist()
        if front_d < danger_dist:
            if self.turn_dir == 0.0:
                self.turn_dir = 1.0 if left_d > right_d else -1.0
            cmd.linear.x = -0.05
            cmd.angular.z = self.turn_dir * turn_speed
        elif front_d < stop_dist:
            if self.turn_dir == 0.0:
                self.turn_dir = 1.0 if left_d > right_d else -1.0
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_dir * turn_speed
        else:
            cmd.linear.x = forward_speed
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
