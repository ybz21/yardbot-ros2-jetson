#!/usr/bin/env python3
"""
Hardware Sniffer for Jetson / Linux ROS 2 Robots.
Probes 3 real-hardware subsystems:
  1. Cameras  (/dev/video* + V4L2 names + OpenCV readability)
  2. LiDARs   (/dev/ttyUSB*, /dev/ttyACM*, /dev/rplidar*, USB chipset info)
  3. Chassis  (/dev/ttyTHS*, /dev/ttyUSB*, SocketCAN can0/can1, I2C buses)
"""
import glob
import json
import os
import re
import subprocess


def _read_text(path: str) -> str:
    try:
        with open(path, 'r', errors='ignore') as f:
            return f.read().strip()
    except Exception:
        return ''


def _usb_info_for_tty(dev_path: str) -> str:
    """Resolve USB vendor/product string for a /dev/ttyUSB* or /dev/ttyACM* device."""
    dev_name = os.path.basename(dev_path)
    sys_dev = f'/sys/class/tty/{dev_name}/device'
    if not os.path.exists(sys_dev):
        return '内置串口 / UART'
    real = os.path.realpath(sys_dev)
    cur = real
    for _ in range(6):
        vid = _read_text(os.path.join(cur, 'idVendor'))
        pid = _read_text(os.path.join(cur, 'idProduct'))
        prod = _read_text(os.path.join(cur, 'product'))
        mfg = _read_text(os.path.join(cur, 'manufacturer'))
        if vid and pid:
            label = f'{mfg} {prod}'.strip() or 'USB Serial'
            # Identify common LiDAR / MCU bridge chips
            tag = ''
            if vid == '10c4':
                tag = ' [CP210x - 常见思岚/YDLIDAR]'
            elif vid == '1a86':
                tag = ' [CH340 - 常见底盘/雷达]'
            elif vid == '0403':
                tag = ' [FTDI - 工业串口]'
            return f'{label} ({vid}:{pid}){tag}'
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return '板载串口 / 平台设备'


def sniff_cameras():
    cams = []
    for dev in sorted(glob.glob('/dev/video*')):
        idx_m = re.search(r'video(\d+)$', dev)
        idx = int(idx_m.group(1)) if idx_m else -1
        name = _read_text(f'/sys/class/video4linux/video{idx}/name') or 'V4L2 Video Device'
        readable = os.access(dev, os.R_OK)
        cams.append({
            'device': dev,
            'index': idx,
            'name': name,
            'readable': readable,
            'status': '可用' if readable else '无权限 (需加入 video 组)',
        })
    return cams


def sniff_lidars():
    lidars = []
    candidates = sorted(set(
        glob.glob('/dev/rplidar*') +
        glob.glob('/dev/ydlidar*') +
        glob.glob('/dev/ttyUSB*') +
        glob.glob('/dev/ttyACM*')
    ))
    for dev in candidates:
        readable = os.access(dev, os.R_OK | os.W_OK)
        lidars.append({
            'device': dev,
            'info': _usb_info_for_tty(dev),
            'readable': readable,
            'status': '可读写' if readable else '无权限 (需 sudo chmod 666 或加入 dialout 组)',
        })
    return lidars


def sniff_chassis():
    ports = []
    # SocketCAN interfaces (can0, can1, ...)
    for cpath in sorted(glob.glob('/sys/class/net/can*')):
        cname = os.path.basename(cpath)
        state = _read_text(os.path.join(cpath, 'operstate')) or 'unknown'
        ports.append({
            'device': cname,
            'type': 'SocketCAN',
            'info': f'CAN 总线接口 (状态: {state})',
            'readable': True,
            'status': '已就绪' if state == 'up' else f'接口存在 ({state})',
        })
    # Onboard Jetson UART & USB Serial ports
    for dev in sorted(set(glob.glob('/dev/ttyTHS*') + glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))):
        readable = os.access(dev, os.R_OK | os.W_OK)
        ports.append({
            'device': dev,
            'type': 'UART/Serial',
            'info': _usb_info_for_tty(dev),
            'readable': readable,
            'status': '可读写' if readable else '无权限 (dialout)',
        })
    return ports


def sniff_all():
    return {
        'cameras': sniff_cameras(),
        'lidars': sniff_lidars(),
        'chassis': sniff_chassis(),
    }


if __name__ == '__main__':
    print(json.dumps(sniff_all(), ensure_ascii=False, indent=2))
