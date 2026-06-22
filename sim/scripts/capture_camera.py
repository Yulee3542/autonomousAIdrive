#!/usr/bin/env python3
"""Save one frame from an image topic to a PNG (for calibration/debugging).
Usage (inside container):  python3 capture_camera.py <out.png> [topic]
   default topic: /camera/image
"""
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class Cap(Node):
    def __init__(self, out, topic):
        super().__init__("capture_camera")
        self.out = out
        self.br = CvBridge()
        self.done = False
        self.create_subscription(Image, topic, self.cb, 10)

    def cb(self, m):
        if self.done:
            return
        img = self.br.imgmsg_to_cv2(m, "bgr8")
        cv2.imwrite(self.out, img)
        self.get_logger().info(f"saved {self.out} shape={img.shape}")
        self.done = True


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/workspace/cam.png"
    topic = sys.argv[2] if len(sys.argv) > 2 else "/camera/image"
    rclpy.init()
    n = Cap(out, topic)
    while rclpy.ok() and not n.done:
        rclpy.spin_once(n, timeout_sec=1.0)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
