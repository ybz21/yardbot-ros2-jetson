#!/usr/bin/env python3
"""
3. Real Chassis Control ROS 2 Driver Template (UART Serial / SocketCAN -> /cmd_vel & /odom + TF)
- Subscribes to /cmd_vel (geometry_msgs/Twist) -> computes (v_left, v_right) -> sends to MCU/CAN
- Reads wheel encoder feedback (or open-loop dead-reckoning in bench mode) -> publishes /odom + odom->base_footprint TF

Usage:
  python3 chassis_driver.py --ros-args -p protocol:=uart -p port:=/dev/ttyTHS0 -p baudrate:=115200
  python3 chassis_driver.py --ros-args -p protocol:=bench_mock   # Bench test without MCU connected
"""
import math
import struct
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class RealChassisDriver(Node):
    def __init__(self):
        super().__init__('real_chassis_driver')
        self.declare_parameter('protocol', 'uart')       # 'uart' | 'can' | 'bench_mock'
        self.declare_parameter('port', '/dev/ttyTHS0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_separation', 0.32)
        self.declare_parameter('wheel_radius', 0.05)

        self.protocol = str(self.get_parameter('protocol').value)
        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation').value)
        self.wheel_rad = float(self.get_parameter('wheel_radius').value)

        self.ser = None
        if self.protocol == 'uart':
            try:
                import serial
                self.ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
                self.get_logger().info(f'真实底盘串口已打开: {self.port} @ {self.baudrate}')
            except Exception as e:
                self.get_logger().warn(f'打开串口 {self.port} 失败 ({e})，自动降级为联调模式（保留 /cmd_vel -> /odom 接口）')
                self.protocol = 'bench_mock'
        elif self.protocol == 'can':
            self.get_logger().info(f'SocketCAN 底盘模式已就绪 ({self.port}) — 请在 send_can_frame() 中填入底盘 CAN 协议 ID')
        else:
            self.get_logger().info('底盘联调模式 (bench_mock) 已启动: 订阅 /cmd_vel 并发布 /odom + TF')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_br = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        self.vx = 0.0
        self.wz = 0.0
        self.last_cmd_t = time.time()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_t = time.time()

        self.create_timer(0.04, self.update_loop)  # 25 Hz

    def encode_uart_frame(self, vx: float, wz: float) -> bytes:
        """
        Standard binary frame hook for STM32 / Arduino MCU:
          Header(0xAA, 0x55) + int16(vx_mm_s) + int16(wz_mrad_s) + checksum(XOR)
        Modify this method to match your chassis controller's exact protocol.
        """
        vx_i = max(-3000, min(3000, int(vx * 1000.0)))
        wz_i = max(-5000, min(5000, int(wz * 1000.0)))
        payload = struct.pack('<BBhh', 0xAA, 0x55, vx_i, wz_i)
        chk = 0
        for b in payload:
            chk ^= b
        return payload + bytes([chk])

    def cmd_cb(self, msg: Twist):
        self.vx = float(msg.linear.x)
        self.wz = float(msg.angular.z)
        self.last_cmd_t = time.time()

        if self.ser and self.ser.is_open:
            try:
                self.ser.write(self.encode_uart_frame(self.vx, self.wz))
            except Exception as e:
                self.get_logger().warn(f'UART 发送失败: {e}')

    def update_loop(self):
        now = time.time()
        dt = min(0.2, max(0.005, now - self.last_t))
        self.last_t = now

        # Watchdog: stop if no /cmd_vel for 0.8s
        if now - self.last_cmd_t > 0.8:
            self.vx = 0.0
            self.wz = 0.0

        # Dead-reckoning integration (replace with encoder ticks from MCU when wired)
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


def main(args=None):
    rclpy.init(args=args)
    node = RealChassisDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
