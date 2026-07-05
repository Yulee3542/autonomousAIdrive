#!/usr/bin/env python3
"""Live viewer: shows a camera/image-type topic in a resizable OpenCV window.
Usage: python3 live_view.py [/topic] (default /camera/image)
"""
import sys
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class Viewer(Node):
    def __init__(self, topic):
        super().__init__('live_view')
        self.br = CvBridge()
        self.topic = topic
        self.create_subscription(Image, topic, self.on_image, 10)
        cv2.namedWindow(topic, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(topic, 640, 480)

    def on_image(self, msg):
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        cv2.imshow(self.topic, img)
        cv2.waitKey(1)


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/camera/image'
    rclpy.init()
    node = Viewer(topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
