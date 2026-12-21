#!/usr/bin/env python3
"""
3. Real Chassis Control ROS 2 Driver (UART Serial / SocketCAN -> /cmd_vel & /odom + TF)
Features:
  - Safety watchdog (0.5s without /cmd_vel -> zero velocity & actively transmit stop frame)
  - Linear / angular velocity safety clamping (max_vx=0.6 m/s, max_wz=1.5 rad/s)
  - Complete UART binary frame encoder & odometry decoder (0xAA 0x55 header + XOR checksum)
  - SocketCAN (can0) sender via python-can or raw socket.AF_CAN with safe fallback
  - Periodic /hardware/chassis/status (std_msgs/String JSON) publishing
  - Graceful SIGINT / SIGTERM shutdown sending stop frame and closing serial/CAN

Usage:
  python3 chassis_driver.py --ros-args -p protocol:=uart -p port:=/dev/ttyTHS0 -p baudrate:=115200
  python3 chassis_driver.py --ros-args -p protocol:=can -p port:=can0
  python3 chassis_driver.py --ros-args -p protocol:=bench_mock
"""
import json
import math
import signal
import socket
import struct
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

FRAME_HEADER = bytes([0xAA, 0x55])
UART_FRAME_LEN = 7
DEFAULT_MAX_VX = 0.6
DEFAULT_MAX_WZ = 1.5
DEFAULT_WATCHDOG_TIMEOUT = 0.5
DEFAULT_CAN_ID = 0x201


def xor_checksum(data: bytes) -> int:
    """Compute single-byte XOR checksum over payload bytes."""
    chk = 0
    for b in data:
        chk ^= b
    return chk & 0xFF


def clamp_velocity(
    vx: float,
    wz: float,
    max_vx: float = DEFAULT_MAX_VX,
    max_wz: float = DEFAULT_MAX_WZ,
) -> Tuple[float, float]:
    """Clamp linear and angular velocity to safe limits, sanitizing NaN/Inf to 0."""
    lim_vx = abs(float(max_vx))
    lim_wz = abs(float(max_wz))
    vx_f = float(vx) if math.isfinite(vx) else 0.0
    wz_f = float(wz) if math.isfinite(wz) else 0.0
    vx_c = max(-lim_vx, min(lim_vx, vx_f))
    wz_c = max(-lim_wz, min(lim_wz, wz_f))
    return vx_c, wz_c


def encode_uart_frame(
    vx: float,
    wz: float,
    max_vx: float = DEFAULT_MAX_VX,
    max_wz: float = DEFAULT_MAX_WZ,
) -> bytes:
    """
    Encode binary UART motion command frame:
      Header(0xAA, 0x55) + int16(vx_mm_s) + int16(wz_mrad_s) + checksum(XOR) = 7 bytes
    """
    vx_c, wz_c = clamp_velocity(vx, wz, max_vx=max_vx, max_wz=max_wz)
    vx_i = max(-32768, min(32767, int(round(vx_c * 1000.0))))
    wz_i = max(-32768, min(32767, int(round(wz_c * 1000.0))))
    payload = struct.pack('<BBhh', 0xAA, 0x55, vx_i, wz_i)
    return payload + bytes([xor_checksum(payload)])


def decode_uart_odom(data: bytes) -> Optional[dict]:
    """
    Decode binary UART odometry feedback frame:
      Header(0xAA, 0x55) + int16(vx_mm_s) + int16(wz_mrad_s) + checksum(XOR) = 7 bytes
    Returns dict with vx (m/s), wz (rad/s), vx_mm_s, wz_mrad_s, or None if invalid.
    """
    if not isinstance(data, (bytes, bytearray)) or len(data) < UART_FRAME_LEN:
        return None

    idx = data.find(FRAME_HEADER)
    if idx < 0 or len(data) - idx < UART_FRAME_LEN:
        return None

    frame = bytes(data[idx:idx + UART_FRAME_LEN])
    payload = frame[:6]
    expected_chk = xor_checksum(payload)
    if frame[6] != expected_chk:
        return None

    _, _, vx_i, wz_i = struct.unpack('<BBhh', payload)
    return {
        'vx': vx_i / 1000.0,
        'wz': wz_i / 1000.0,
        'vx_mm_s': vx_i,
        'wz_mrad_s': wz_i,
    }


def encode_can_payload(
    vx: float,
    wz: float,
    max_vx: float = DEFAULT_MAX_VX,
    max_wz: float = DEFAULT_MAX_WZ,
) -> bytes:
    """Encode 8-byte CAN data payload: 0xAA 0x55 + int16(vx_mm_s) + int16(wz_mrad_s) + 0x00 + XOR."""
    vx_c, wz_c = clamp_velocity(vx, wz, max_vx=max_vx, max_wz=max_wz)
    vx_i = max(-32768, min(32767, int(round(vx_c * 1000.0))))
    wz_i = max(-32768, min(32767, int(round(wz_c * 1000.0))))
    head = struct.pack('<BBhhB', 0xAA, 0x55, vx_i, wz_i, 0x00)
    return head + bytes([xor_checksum(head)])


class RealChassisDriver(Node):
    def __init__(self):
        super().__init__('real_chassis_driver')
        self.declare_parameter('protocol', 'uart')       # 'uart' | 'can' | 'bench_mock'
        self.declare_parameter('port', '/dev/ttyTHS0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_separation', 0.32)
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('max_vx', DEFAULT_MAX_VX)
        self.declare_parameter('max_wz', DEFAULT_MAX_WZ)
        self.declare_parameter('watchdog_timeout', DEFAULT_WATCHDOG_TIMEOUT)
        self.declare_parameter('can_id', DEFAULT_CAN_ID)
        self.declare_parameter('status_interval', 1.0)

        self.protocol = str(self.get_parameter('protocol').value)
        self.requested_protocol = self.protocol
        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.wheel_rad = float(self.get_parameter('wheel_radius').value)
        self.max_vx = abs(float(self.get_parameter('max_vx').value))
        self.max_wz = abs(float(self.get_parameter('max_wz').value))
        self.watchdog_timeout = max(0.05, float(self.get_parameter('watchdog_timeout').value))
        self.can_id = int(self.get_parameter('can_id').value)
        self.status_interval = max(0.2, float(self.get_parameter('status_interval').value))

        self.ser = None
        self.can_bus = None
        self.can_sock = None
        self.can_backend = ''
        self.connected = False
        self.errors = 0
        self.last_error = ''
        self._shutdown_done = False

        if self.protocol == 'uart':
            self._init_uart()
        elif self.protocol == 'can':
            self._init_can()
        else:
            self.connected = True
            self.get_logger().info('底盘联调模式 (bench_mock) 已启动: 订阅 /cmd_vel 并发布 /odom + TF')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.status_pub = self.create_publisher(String, '/hardware/chassis/status', 5)
        self.tf_br = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        self.vx = 0.0
        self.wz = 0.0
        self.watchdog_triggered = False
        now = time.monotonic()
        self.last_cmd_t = now
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_t = now

        self.create_timer(0.04, self.update_loop)  # 25 Hz
        self.create_timer(self.status_interval, self.publish_status)

    def _init_uart(self):
        try:
            import serial
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
            self.connected = True
            self.get_logger().info(f'真实底盘串口已打开: {self.port} @ {self.baudrate}')
        except Exception as e:
            self.errors += 1
            self.last_error = f'UART 打开失败: {e}'
            self.get_logger().warn(
                f'打开串口 {self.port} 失败 ({e})，自动降级为联调模式（保留 /cmd_vel -> /odom 接口）'
            )
            self.protocol = 'bench_mock'
            self.connected = False

    def _init_can(self):
        # 1. Try python-can first
        try:
            import can
            try:
                self.can_bus = can.interface.Bus(channel=self.port, interface='socketcan')
            except TypeError:
                self.can_bus = can.interface.Bus(channel=self.port, bustype='socketcan')
            self.can_backend = 'python-can'
            self.connected = True
            self.get_logger().info(
                f'SocketCAN 底盘总线已通过 python-can 打开 ({self.port}, ID=0x{self.can_id:X})'
            )
            return
        except Exception as e_pycan:
            pycan_err = str(e_pycan)

        # 2. Fallback to native Linux socket.AF_CAN
        if hasattr(socket, 'AF_CAN') and hasattr(socket, 'CAN_RAW'):
            sock = None
            try:
                sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                sock.bind((self.port,))
                self.can_sock = sock
                self.can_backend = 'socket_af_can'
                self.connected = True
                self.get_logger().info(
                    f'SocketCAN 底盘总线已通过 socket.AF_CAN 打开 ({self.port}, ID=0x{self.can_id:X})'
                )
                return
            except Exception as e_sock:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass
                sock_err = str(e_sock)
        else:
            sock_err = '当前平台不支持 socket.AF_CAN'

        # 3. Safe degradation to bench_mock
        self.errors += 1
        self.last_error = f'SocketCAN 初始化失败 (python-can: {pycan_err}; AF_CAN: {sock_err})'
        self.get_logger().warn(
            f'SocketCAN ({self.port}) 不可用 ({self.last_error})，安全降级为联调模式 (bench_mock)'
        )
        self.protocol = 'bench_mock'
        self.connected = False

    def encode_uart_frame(self, vx: float, wz: float) -> bytes:
        return encode_uart_frame(vx, wz, max_vx=self.max_vx, max_wz=self.max_wz)

    def decode_uart_odom(self, data: bytes) -> Optional[dict]:
        return decode_uart_odom(data)

    def send_can_frame(self, vx: float, wz: float) -> bool:
        payload = encode_can_payload(vx, wz, max_vx=self.max_vx, max_wz=self.max_wz)
        if self.can_bus is not None:
            try:
                import can
                msg = can.Message(
                    arbitration_id=self.can_id,
                    data=payload,
                    is_extended_id=False,
                )
                self.can_bus.send(msg)
                return True
            except Exception as e:
                self.errors += 1
                self.last_error = f'CAN(python-can) 发送失败: {e}'
                self.get_logger().warn(self.last_error)
                return False

        if self.can_sock is not None:
            try:
                # Linux struct can_frame: uint32 can_id, uint8 can_dlc, 3 pad bytes, 8 data bytes
                can_frame = struct.pack('=IB3x8s', self.can_id, len(payload), payload)
                self.can_sock.send(can_frame)
                return True
            except Exception as e:
                self.errors += 1
                self.last_error = f'CAN(AF_CAN) 发送失败: {e}'
                self.get_logger().warn(self.last_error)
                return False

        return False

    def send_motion_command(self, vx: float, wz: float) -> bool:
        vx_c, wz_c = clamp_velocity(vx, wz, max_vx=self.max_vx, max_wz=self.max_wz)
        if self.protocol == 'uart' and self.ser and getattr(self.ser, 'is_open', False):
            try:
                self.ser.write(self.encode_uart_frame(vx_c, wz_c))
                return True
            except Exception as e:
                self.errors += 1
                self.last_error = f'UART 发送失败: {e}'
                self.get_logger().warn(self.last_error)
                return False
        if self.protocol == 'can':
            return self.send_can_frame(vx_c, wz_c)
        return True

    def send_stop_frame(self) -> bool:
        return self.send_motion_command(0.0, 0.0)

    def cmd_cb(self, msg: Twist):
        vx_c, wz_c = clamp_velocity(
            float(msg.linear.x),
            float(msg.angular.z),
            max_vx=self.max_vx,
            max_wz=self.max_wz,
        )
        self.vx = vx_c
        self.wz = wz_c
        self.last_cmd_t = time.monotonic()
        self.watchdog_triggered = False
        self.send_motion_command(self.vx, self.wz)

    def _poll_uart_odom(self):
        if self.protocol != 'uart' or not self.ser or not getattr(self.ser, 'is_open', False):
            return
        try:
            waiting = getattr(self.ser, 'in_waiting', 0)
            if waiting >= UART_FRAME_LEN:
                raw = self.ser.read(waiting)
                decoded = self.decode_uart_odom(raw)
                if decoded is not None:
                    self.vx, self.wz = clamp_velocity(
                        decoded['vx'], decoded['wz'], max_vx=self.max_vx, max_wz=self.max_wz
                    )
        except Exception as e:
            self.errors += 1
            self.last_error = f'UART 读取里程计失败: {e}'

    def update_loop(self):
        now = time.monotonic()
        dt = min(0.2, max(0.005, now - self.last_t))
        self.last_t = now

        # Safety watchdog: zero velocity and send stop frame if no /cmd_vel within watchdog_timeout (0.5s)
        if now - self.last_cmd_t > self.watchdog_timeout:
            if self.vx != 0.0 or self.wz != 0.0 or not self.watchdog_triggered:
                self.vx = 0.0
                self.wz = 0.0
                self.watchdog_triggered = True
                self.send_stop_frame()

        self._poll_uart_odom()

        # Dead-reckoning integration (uses MCU encoder feedback when received over UART)
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt
        self.yaw += self.wz * dt
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)
        stamp = self.get_clock().now().to_msg()

        # Broadcast odom -> base_footprint TF
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_br.sendTransform(t)

        # Publish /odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom)

    def build_status_payload(self) -> dict:
        return {
            'protocol': self.requested_protocol,
            'active_protocol': self.protocol,
            'port': self.port,
            'connected': self.connected,
            'can_backend': self.can_backend,
            'vx': round(self.vx, 4),
            'wz': round(self.wz, 4),
            'x': round(self.x, 4),
            'y': round(self.y, 4),
            'yaw': round(self.yaw, 4),
            'max_vx': self.max_vx,
            'max_wz': self.max_wz,
            'watchdog_timeout': self.watchdog_timeout,
            'watchdog_triggered': self.watchdog_triggered,
            'errors': self.errors,
            'last_error': self.last_error,
        }

    def publish_status(self):
        if self._shutdown_done:
            return
        msg = String()
        msg.data = json.dumps(self.build_status_payload(), ensure_ascii=False)
        self.status_pub.publish(msg)

    def shutdown_hardware(self):
        """Idempotently transmit a stop frame and close serial / CAN handles."""
        if self._shutdown_done:
            return
        self._shutdown_done = True
        self.vx = 0.0
        self.wz = 0.0
        try:
            self.send_stop_frame()
        except Exception:
            pass
        if self.ser is not None:
            try:
                if getattr(self.ser, 'is_open', False):
                    self.ser.close()
            except Exception:
                pass
            self.ser = None
        if self.can_bus is not None:
            try:
                self.can_bus.shutdown()
            except Exception:
                pass
            self.can_bus = None
        if self.can_sock is not None:
            try:
                self.can_sock.close()
            except Exception:
                pass
            self.can_sock = None
        self.connected = False

    def destroy_node(self):
        self.shutdown_hardware()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealChassisDriver()

    def _handle_signal(signum, _frame):
        node.get_logger().info(f'收到退出信号 ({signum})，正在下发停车帧并关闭底盘接口...')
        node.shutdown_hardware()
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
