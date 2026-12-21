#!/usr/bin/env python3
"""
1. Real Camera ROS 2 Driver Node (V4L2 / USB / CSI Camera -> /camera/image_raw)
Usage:
  python3 camera_driver.py --ros-args -p device:=/dev/video0 -p width:=640 -p height:=480 -p fps:=15
"""
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class RealCameraDriver(Node):
    def __init__(self):
        super().__init__('real_camera_driver')
        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 15)
        self.declare_parameter('frame_id', 'camera_link')

        dev = str(self.get_parameter('device').value)
        w = int(self.get_parameter('width').value)
        h = int(self.get_parameter('height').value)
        fps = max(1, int(self.get_parameter('fps').value))
        self.frame_id = str(self.get_parameter('frame_id').value)

        self.pub = self.create_publisher(Image, '/camera/image_raw', 5)
        self.bridge = CvBridge()

        src = int(dev) if dev.isdigit() else dev
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            self.get_logger().error(f'无法打开真实摄像头设备: {dev}')
            raise RuntimeError(f'Cannot open camera {dev}')

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.get_logger().info(f'真实摄像头已启动: {dev} ({w}x{h} @ {fps}fps) -> /camera/image_raw')

        self.create_timer(1.0 / fps, self.capture_and_pub)

    def capture_and_pub(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealCameraDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
