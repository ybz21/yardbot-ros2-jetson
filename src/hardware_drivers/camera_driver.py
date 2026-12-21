#!/usr/bin/env python3
"""
1. Real Camera ROS 2 Driver Node (V4L2 / USB / CSI Camera -> /camera/image_raw)
Features:
  - USB hot-plug & disconnect auto-reconnect with exponential backoff (1s -> 5s), never crashes on startup
  - V4L2 MJPG -> YUYV -> default backend fallback
  - Frame read timeout monitoring
  - Periodic /hardware/camera/status (std_msgs/String JSON) publishing
  - Graceful VideoCapture release on SIGINT / SIGTERM

Usage:
  python3 camera_driver.py --ros-args -p device:=/dev/video0 -p width:=640 -p height:=480 -p fps:=15
"""
from collections import deque
import json
import signal
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


CAMERA_TYPES = ('usb_v4l2', 'jetson_csi', 'rtsp', 'realsense', 'orbbec')


def build_csi_gstreamer_pipeline(
    sensor_id: int = 0,
    width: int = 640,
    height: int = 480,
    fps: int = 15,
    flip_method: int = 0,
) -> str:
    """Build NVIDIA Jetson hardware-accelerated nvarguscamerasrc GStreamer pipeline (IMX219/IMX477)."""
    return (
        f'nvarguscamerasrc sensor-id={int(sensor_id)} ! '
        f'video/x-raw(memory:NVMM), width=(int){int(width)}, height=(int){int(height)}, '
        f'format=(string)NV12, framerate=(fraction){int(fps)}/1 ! '
        f'nvvidconv flip-method={int(flip_method)} ! '
        f'video/x-raw, width=(int){int(width)}, height=(int){int(height)}, format=(string)BGRx ! '
        f'videoconvert ! video/x-raw, format=(string)BGR ! appsink drop=true max-buffers=1'
    )


def compute_backoff(attempt: int, base: float = 1.0, max_backoff: float = 5.0) -> float:
    """Compute exponential backoff delay (1s -> 2s -> 4s -> 5s cap)."""
    if attempt <= 0:
        return base
    return min(max_backoff, base * (2 ** (attempt - 1)))


class RealCameraDriver(Node):
    def __init__(self):
        super().__init__('real_camera_driver')
        self.declare_parameter('camera_type', 'usb_v4l2')
        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('rtsp_url', '')
        self.declare_parameter('sensor_id', 0)
        self.declare_parameter('flip_method', 0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 15)
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('frame_timeout', 3.0)
        self.declare_parameter('status_interval', 1.0)
        self.declare_parameter('reconnect_min_sec', 1.0)
        self.declare_parameter('reconnect_max_sec', 5.0)

        self.camera_type = str(self.get_parameter('camera_type').value).strip().lower() or 'usb_v4l2'
        self.device = str(self.get_parameter('device').value)
        self.rtsp_url = str(self.get_parameter('rtsp_url').value).strip()
        self.sensor_id = int(self.get_parameter('sensor_id').value)
        self.flip_method = int(self.get_parameter('flip_method').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = max(1, int(self.get_parameter('fps').value))
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.frame_timeout = max(0.5, float(self.get_parameter('frame_timeout').value))
        self.status_interval = max(0.2, float(self.get_parameter('status_interval').value))
        self.reconnect_min_sec = max(0.2, float(self.get_parameter('reconnect_min_sec').value))
        self.reconnect_max_sec = max(self.reconnect_min_sec, float(self.get_parameter('reconnect_max_sec').value))

        self.pub = self.create_publisher(Image, '/camera/image_raw', 5)
        self.status_pub = self.create_publisher(String, '/hardware/camera/status', 5)
        self.bridge = CvBridge()

        self.cap = None
        self.connected = False
        self.pixel_format = ''
        self.actual_width = self.width
        self.actual_height = self.height
        self.measured_fps = 0.0
        self.errors = 0
        self.last_error = ''
        self.reconnect_attempts = 0
        self.next_reconnect_time = 0.0
        self.last_frame_time = time.monotonic()
        self.consecutive_read_failures = 0
        self._frame_times = deque(maxlen=30)
        self._stopping = False

        # Try initial open; on failure stay alive and retry with exponential backoff.
        self._open_camera()

        self.create_timer(1.0 / self.fps, self.capture_and_pub)
        self.create_timer(self.status_interval, self.publish_status)

    def _configure_capture(self, cap, fourcc_name: str = ''):
        if fourcc_name:
            try:
                fourcc = cv2.VideoWriter_fourcc(*fourcc_name)
                cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            except Exception:
                pass
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        if hasattr(cv2, 'CAP_PROP_BUFFERSIZE'):
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass

    def _try_open_with_backend(self, src, backend, fourcc_name: str):
        cap = None
        try:
            cap = cv2.VideoCapture(src, backend) if backend is not None else cv2.VideoCapture(src)
            if not cap or not cap.isOpened():
                if cap:
                    cap.release()
                return None, None
            self._configure_capture(cap, fourcc_name)
            ok, frame = cap.read()
            if ok and frame is not None:
                return cap, frame
            cap.release()
            return None, None
        except Exception:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            return None, None

    def _open_camera(self) -> bool:
        """Open camera according to camera_type (usb_v4l2 / jetson_csi / rtsp / realsense / orbbec)."""
        self.release_capture()
        attempts = []

        is_rtsp = self.camera_type == 'rtsp' or self.device.startswith(('rtsp://', 'http://', 'https://'))
        if self.camera_type == 'jetson_csi':
            pipeline = build_csi_gstreamer_pipeline(
                sensor_id=self.sensor_id,
                width=self.width,
                height=self.height,
                fps=self.fps,
                flip_method=self.flip_method,
            )
            gst_backend = getattr(cv2, 'CAP_GSTREAMER', None)
            attempts.append((pipeline, gst_backend, 'NVARGUS_CSI'))
            src = int(self.device) if self.device.isdigit() else self.device
            attempts.append((src, None, 'DEFAULT'))
        elif is_rtsp:
            url = self.rtsp_url or self.device
            ffmpeg_backend = getattr(cv2, 'CAP_FFMPEG', None)
            if ffmpeg_backend is not None:
                attempts.append((url, ffmpeg_backend, 'RTSP_FFMPEG'))
            attempts.append((url, None, 'RTSP_DEFAULT'))
        else:
            src = int(self.device) if self.device.isdigit() else self.device
            v4l2_backend = getattr(cv2, 'CAP_V4L2', None)
            if v4l2_backend is not None:
                attempts.append((src, v4l2_backend, 'MJPG'))
                attempts.append((src, v4l2_backend, 'YUYV'))
            attempts.append((src, None, ''))

        for target_src, backend, fmt in attempts:
            fourcc = fmt if fmt in ('MJPG', 'YUYV') else ''
            cap, frame = self._try_open_with_backend(target_src, backend, fourcc)
            if cap is not None:
                self.cap = cap
                self.connected = True
                self.pixel_format = fmt or 'DEFAULT'
                if frame is not None and hasattr(frame, 'shape') and len(frame.shape) >= 2:
                    self.actual_height = int(frame.shape[0])
                    self.actual_width = int(frame.shape[1])
                else:
                    self.actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or self.width)
                    self.actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or self.height)
                self.reconnect_attempts = 0
                self.consecutive_read_failures = 0
                self.last_error = ''
                self.last_frame_time = time.monotonic()
                self._frame_times.clear()
                self.get_logger().info(
                    f'真实摄像头已启动: {self.device} ({self.actual_width}x{self.actual_height} '
                    f'@ {self.fps}fps, {self.pixel_format}) -> /camera/image_raw'
                )
                return True

        self._schedule_reconnect(f'无法打开摄像头设备 {self.device}（已尝试 V4L2 MJPG/YUYV 与默认后端）')
        return False

    def _schedule_reconnect(self, reason: str):
        self.release_capture()
        self.errors += 1
        self.reconnect_attempts += 1
        self.last_error = reason
        self.measured_fps = 0.0
        self._frame_times.clear()
        delay = compute_backoff(
            self.reconnect_attempts,
            base=self.reconnect_min_sec,
            max_backoff=self.reconnect_max_sec,
        )
        self.next_reconnect_time = time.monotonic() + delay
        self.get_logger().warn(
            f'摄像头断开/打开失败: {reason}，将在 {delay:.1f}s 后第 {self.reconnect_attempts} 次重连'
        )

    def _update_fps(self, now: float):
        self._frame_times.append(now)
        if len(self._frame_times) >= 2:
            span = self._frame_times[-1] - self._frame_times[0]
            if span > 0.0:
                self.measured_fps = round((len(self._frame_times) - 1) / span, 2)

    def capture_and_pub(self):
        if self._stopping:
            return

        now = time.monotonic()
        if not self.connected or self.cap is None:
            if now >= self.next_reconnect_time:
                self._open_camera()
            return

        try:
            ok, frame = self.cap.read()
        except Exception as e:
            self._schedule_reconnect(f'读取帧异常: {e}')
            return

        if not ok or frame is None:
            self.consecutive_read_failures += 1
            elapsed = now - self.last_frame_time
            if elapsed >= self.frame_timeout or self.consecutive_read_failures >= max(5, self.fps):
                self._schedule_reconnect(f'帧读取超时 ({elapsed:.1f}s) 或 USB 热插拔断开')
            return

        self.consecutive_read_failures = 0
        self.last_frame_time = now
        self._update_fps(now)
        if hasattr(frame, 'shape') and len(frame.shape) >= 2:
            self.actual_height = int(frame.shape[0])
            self.actual_width = int(frame.shape[1])

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

    def build_status_payload(self) -> dict:
        return {
            'connected': self.connected,
            'fps': round(self.measured_fps, 2) if self.connected else 0.0,
            'resolution': f'{self.actual_width}x{self.actual_height}',
            'device': self.device,
            'errors': self.errors,
            'pixel_format': self.pixel_format,
            'reconnect_attempts': self.reconnect_attempts,
            'last_error': self.last_error,
        }

    def publish_status(self):
        if self._stopping:
            return
        msg = String()
        msg.data = json.dumps(self.build_status_payload(), ensure_ascii=False)
        self.status_pub.publish(msg)

    def release_capture(self):
        self.connected = False
        if getattr(self, 'cap', None) is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None

    def destroy_node(self):
        self._stopping = True
        self.release_capture()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealCameraDriver()

    def _handle_signal(signum, _frame):
        node.get_logger().info(f'收到退出信号 ({signum})，正在优雅释放摄像头...')
        node._stopping = True
        node.release_capture()
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
