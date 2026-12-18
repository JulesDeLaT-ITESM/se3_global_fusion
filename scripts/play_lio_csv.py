#!/usr/bin/env python3
"""Republish a lossless benchmark_bag pose CSV as Leg-KILO's /lio/odometry, paced by delivered GNSS fixes.

usage: lio_player.py <benchmark.csv> <sensor_to_epoch_offset_s> [latency_s]
Stamps stay on the sensor clock, as Leg-KILO publishes them; a pose goes out
once a GNSS fix stamped past its epoch time plus latency has been delivered.
Pacing on delivered fixes rather than /clock matters: at several times real
time ros2 bag play falls behind reading the lidar-heavy chunks while /clock
runs on, which made fixes reach the node seconds after the matching LIO pose.
"""
import sys

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sbg_driver.msg import SbgGpsPos


class Player(Node):
    def __init__(self, path, offset, latency):
        super().__init__('lio_csv_player')
        d = np.genfromtxt(path, delimiter=',', names=True, invalid_raise=False)
        self.d = d[~np.isnan(d['qz'])]
        self.due = self.d['timestamp'] + offset + latency
        self.i = 0
        self.pub = self.create_publisher(
            Odometry, '/lio/odometry', QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(SbgGpsPos, '/sbg/gps_pos', self.on_clock, qos_profile_sensor_data)

    def on_clock(self, c):
        now = c.header.stamp.sec + c.header.stamp.nanosec * 1e-9
        while self.i < len(self.d) and self.due[self.i] <= now:
            r = self.d[self.i]
            m = Odometry()
            ns = int(round(r['timestamp'] * 1e9))
            m.header.stamp.sec, m.header.stamp.nanosec = ns // 10**9, ns % 10**9
            m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
            p, q = m.pose.pose.position, m.pose.pose.orientation
            p.x, p.y, p.z = float(r['x']), float(r['y']), float(r['z'])
            q.w, q.x, q.y, q.z = float(r['qw']), float(r['qx']), float(r['qy']), float(r['qz'])
            self.pub.publish(m)
            self.i += 1
            if self.i % 5000 == 0:
                self.get_logger().info(f'{self.i}/{len(self.d)} poses')


def main():
    rclpy.init()
    latency = float(sys.argv[3]) if len(sys.argv) > 3 else 0.1
    rclpy.spin(Player(sys.argv[1], float(sys.argv[2]), latency))


if __name__ == '__main__':
    main()
