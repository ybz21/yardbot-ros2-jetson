#!/usr/bin/env python3
"""
2. Real 2D LiDAR ROS 2 Driver Launcher / Adapter (RPLIDAR / YDLIDAR / Custom Serial -> /scan)
Usage:
  python3 lidar_driver.py --brand rplidar --port /dev/ttyUSB0 --baudrate 115200
"""
import argparse
import os
import shutil
import subprocess
import sys


def main():
    ap = argparse.ArgumentParser(description='YardBot Real 2D LiDAR Driver Wrapper')
    ap.add_argument('--brand', default='rplidar', choices=['rplidar', 'ydlidar', 'custom'])
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baudrate', type=int, default=115200)
    ap.add_argument('--frame_id', default='laser_link')
    args = ap.parse_args()

    if not os.path.exists(args.port):
        print(f'[LiDAR Driver] 设备不存在: {args.port}（请检查雷达 USB 接线与供电）', flush=True)
        sys.exit(1)

    if args.brand == 'rplidar':
        # Uses standard ROS 2 rplidar_ros package (sudo apt install ros-foxy-rplidar-ros)
        cmd = [
            'ros2', 'run', 'rplidar_ros', 'rplidar_composition',
            '--ros-args',
            '-p', f'serial_port:={args.port}',
            '-p', f'serial_baudrate:={args.baudrate}',
            '-p', f'frame_id:={args.frame_id}',
            '-p', 'angle_compensate:=true',
        ]
    elif args.brand == 'ydlidar':
        cmd = [
            'ros2', 'run', 'ydlidar_ros2_driver', 'ydlidar_ros2_driver_node',
            '--ros-args',
            '-p', f'port:={args.port}',
            '-p', f'baudrate:={args.baudrate}',
            '-p', f'frame_id:={args.frame_id}',
        ]
    else:
        print(f'[LiDAR Driver] 自定义雷达串口占位已就绪: {args.port} @ {args.baudrate} -> 请在此接入厂商 SDK 发布 /scan', flush=True)
        sys.exit(0)

    print(f'[LiDAR Driver] Launching: {" ".join(cmd)}', flush=True)
    os.execvp(cmd[0], cmd)


if __name__ == '__main__':
    main()
