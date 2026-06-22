#!/usr/bin/env python3
"""Log lane signals + command + ground-truth d while the stack drives.
Usage: python3 sig_log.py <seconds> > /tmp/sig.csv
Columns: t, road_pos, heading, steer, speed
"""
import sys
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist


class Log(Node):
    def __init__(self):
        super().__init__("sig_log")
        self.u = self.h = self.st = self.sp = 0.0
        self.create_subscription(Float32, "/lane/road_pos", lambda m: setattr(self, "u", m.data), 10)
        self.create_subscription(Float32, "/lane/heading_error", lambda m: setattr(self, "h", m.data), 10)
        self.create_subscription(Twist, "/av/cmd_vel", self.cmd, 10)
        self.t0 = time.monotonic()
        self.create_timer(1.0 / 15, self.tick)
        print("t,road_pos,heading,steer,speed")

    def cmd(self, m):
        self.st, self.sp = m.angular.z, m.linear.x

    def tick(self):
        print(f"{time.monotonic() - self.t0:.2f},{self.u:.3f},{self.h:.3f},"
              f"{self.st:.3f},{self.sp:.3f}", flush=True)


rclpy.init()
n = Log()
end = time.monotonic() + float(sys.argv[1] if len(sys.argv) > 1 else 12)
while rclpy.ok() and time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
