#!/usr/bin/env python3
"""Obstacle detector (2D LiDAR) for the obstacle-avoidance mission.

Scans the front sector of /scan for the nearest obstacle and compares left vs
right clearance to recommend which way to swerve.

Publishes:
  /obstacle/ahead     std_msgs/Bool      obstacle within trigger distance ahead
  /obstacle/distance  std_msgs/Float32   nearest front range (m), inf if clear
  /obstacle/avoid_dir std_msgs/Float32   +1 swerve LEFT, -1 swerve RIGHT, 0 none
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__("obstacle_detector")
        self.declare_parameter("trigger_dist", 1.6)   # start avoiding within this range
        self.declare_parameter("front_half_angle", 0.35)  # rad, +/- defines "ahead"
        self.declare_parameter("side_angle", 1.30)     # rad, outer edge of side sectors
        self.declare_parameter("min_range", 0.12)      # ignore closer (self/noise)

        self.trig = float(self.get_parameter("trigger_dist").value)
        self.fha = float(self.get_parameter("front_half_angle").value)
        self.sa = float(self.get_parameter("side_angle").value)
        self.minr = float(self.get_parameter("min_range").value)

        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.pub_ahead = self.create_publisher(Bool, "/obstacle/ahead", 10)
        self.pub_dist = self.create_publisher(Float32, "/obstacle/distance", 10)
        self.pub_dir = self.create_publisher(Float32, "/obstacle/avoid_dir", 10)
        self.get_logger().info("obstacle_detector started (2D LiDAR)")

    def _sector(self, ranges, angles, lo, hi):
        """Return (min_range, bearing_of_min) within [lo,hi]."""
        m = (angles >= lo) & (angles <= hi) & (ranges > self.minr) & np.isfinite(ranges)
        if not np.any(m):
            return math.inf, 0.0
        idx = np.argmin(np.where(m, ranges, np.inf))
        return float(ranges[idx]), float(angles[idx])

    def on_scan(self, msg):
        n = len(msg.ranges)
        angles = msg.angle_min + np.arange(n) * msg.angle_increment
        ranges = np.array(msg.ranges, dtype=np.float32)
        ranges[ranges >= msg.range_max] = math.inf

        front, bearing = self._sector(ranges, angles, -self.fha, self.fha)
        left, _ = self._sector(ranges, angles, self.fha, self.sa)
        right, _ = self._sector(ranges, angles, -self.sa, -self.fha)

        ahead = front < self.trig
        avoid_dir = 0.0
        if ahead:
            if abs(bearing) > 0.08:
                # steer away from the obstacle's side (+bearing = left -> go right)
                avoid_dir = -1.0 if bearing > 0 else 1.0
            else:
                # dead ahead: swerve toward the side with more clearance
                avoid_dir = 1.0 if left >= right else -1.0

        self.pub_ahead.publish(Bool(data=bool(ahead)))
        self.pub_dist.publish(Float32(data=float(front if math.isfinite(front) else 99.0)))
        self.pub_dir.publish(Float32(data=avoid_dir))


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
