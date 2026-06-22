#!/usr/bin/env python3
"""Log odom + lane position for a few seconds, print a summary.
Usage (in container):  python3 trajectory.py [seconds]
The 'pos' column is /lane/road_pos (0 = centered in the held lane).
"""
import sys
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


class Logger(Node):
    def __init__(self, secs):
        super().__init__("trajectory")
        self.secs = secs
        self.rows = []
        self.pos = 0.0
        self.create_subscription(Odometry, "/av/odom", self.on_odom, 20)
        self.create_subscription(Float32, "/lane/road_pos", self.on_pos, 20)
        self.t0 = self.get_clock().now()
        self.timer = self.create_timer(0.2, self.tick)

    def on_pos(self, m):
        self.pos = m.data

    def on_odom(self, m):
        self.last = m.pose.pose

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        if not hasattr(self, "last"):
            return
        p = self.last.position
        self.rows.append((t, p.x, p.y, self.pos))
        if t >= self.secs:
            self.report()
            rclpy.shutdown()

    def report(self):
        poss = [abs(r[3]) for r in self.rows]
        print(f"samples={len(self.rows)} duration={self.rows[-1][0]:.1f}s")
        print(f"path: start=({self.rows[0][1]:.2f},{self.rows[0][2]:.2f}) "
              f"end=({self.rows[-1][1]:.2f},{self.rows[-1][2]:.2f})")
        print(f"|road_pos|: mean={sum(poss)/len(poss):.3f} max={max(poss):.3f}")
        for r in self.rows[::5]:
            print(f"  t={r[0]:4.1f}  x={r[1]:6.2f}  y={r[2]:6.2f}  pos={r[3]:+.2f}")


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    rclpy.init()
    n = Logger(secs)
    rclpy.spin(n)


if __name__ == "__main__":
    main()
