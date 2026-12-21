#!/usr/bin/env python3
"""
Universal Hardware & Sensor Sniffer for Jetson / Linux ROS 2 Robots.
Designed for both robotics engineers and vibe coders (zero-config hardware discovery).

Probes all common robotics buses & subsystems:
  1. Cameras        (/dev/video* + V4L2 names + USB/CSI detection)
  2. LiDARs         (/dev/rplidar*, /dev/ydlidar*, /dev/ttyUSB*, /dev/ttyACM*, USB chipset)
  3. Chassis        (SocketCAN can0/can1 with bitrate/state, /dev/ttyTHS*, /dev/ttyUSB*, /dev/ttyACM*)
  4. USB Devices    (/sys/bus/usb/devices/* full robotics VID:PID fingerprint database)
  5. Extra Sensors  (Audio/Speaker for voice greeting, I2C bus/IMU/PWM, Ethernet/RTSP network, GPIO/SPI)
  6. Smart Match    (Auto-recommended config + Plug-in Diff + Vibe Coder AI Prompt generator)

Fault-tolerant: missing /sys paths or system tools never raise uncaught exceptions.
"""
import argparse
import glob
import json
import os
import re
import subprocess
import time
from typing import Any, Dict, List, Optional, Tuple


# Vendor-level robotics hardware fingerprints: vid -> (chipset/brand, note)
USB_VENDOR_CHIPS = {
    '10c4': ('CP210x', '常见思岚 RPLIDAR / YDLIDAR 雷达'),
    '1a86': ('CH340/CH341', '常见底盘 / 激光雷达串口'),
    '0403': ('FTDI', '工业串口 / IMU / 雷达'),
    '067b': ('PL2303', 'USB 串口桥接'),
    '0483': ('STM32 VCP', '常见底盘下位机 / 飞控'),
    '2341': ('Arduino', '常见底盘下位机'),
    '303a': ('ESP32', 'MCU 串口 / 底盘控制器'),
    '2e8a': ('RP2040/Pico', 'MCU 串口'),
    '16c0': ('Teensy/V-USB', '微控制器 / 底盘串口'),
    '8086': ('Intel RealSense', '深度相机 (D435/D455)'),
    '2bc5': ('Orbbec', '奥比中光深度相机'),
    '03e7': ('Luxonis OAK-D', 'AI 深度相机'),
    '2b03': ('Stereolabs ZED', '双目深度相机'),
    '046d': ('Logitech', 'USB 摄像头'),
    '2bdf': ('Hikvision', '海康 USB 相机'),
    '15d1': ('Hokuyo', '北阳 2D 激光雷达'),
    '1d50': ('CANable/GS_USB', 'USB-CAN 底盘适配器'),
    '0c72': ('PEAK PCAN', '工业 USB-CAN 适配器'),
    '1546': ('u-blox', 'GPS / GNSS 定位模块'),
    '2639': ('Xsens', '工业高精度 IMU'),
    '199b': ('MicroStrain', '工业高精度 IMU'),
    '2886': ('Seeed ReSpeaker', '麦克风阵列 / 语音交互'),
    '0d8c': ('C-Media Audio', 'USB 声卡 / 扬声器'),
}

# Exact VID:PID fingerprints: (vid, pid) -> (chipset/brand, note)
USB_VID_PID_CHIPS = {
    ('10c4', 'ea60'): ('CP2102/CP210x', '常见思岚 RPLIDAR / YDLIDAR'),
    ('10c4', 'ea70'): ('CP2105 Dual UART', '双通道 USB 串口'),
    ('1a86', '7523'): ('CH340', '常见底盘 / 雷达 / 维特 IMU'),
    ('1a86', '55d4'): ('CH9102', '高速 USB 串口 (常见 LD19/雷达)'),
    ('1a86', '5523'): ('CH341', 'USB 串口/I2C'),
    ('0403', '6001'): ('FT232R', '工业串口'),
    ('0403', '6010'): ('FT2232', '双通道工业串口'),
    ('0483', '5740'): ('STM32 Virtual COM', '底盘下位机'),
    ('15d1', '0000'): ('Hokuyo URG', '北阳 2D 激光雷达'),
    ('1d50', '606f'): ('CANable / candleLight', 'USB-CAN 底盘总线'),
    ('067b', '2303'): ('PL2303', 'USB 串口桥接'),
    ('16c0', '0483'): ('Teensyduino', 'Teensy 底盘下位机'),
}

# Category inference rules for universal USB classification
USB_VENDOR_CATEGORY = {
    '8086': ('camera', 'high', '深度相机 (Intel RealSense)'),
    '2bc5': ('camera', 'high', '深度相机 (奥比中光 Orbbec)'),
    '03e7': ('camera', 'high', 'AI 深度相机 (OAK-D)'),
    '2b03': ('camera', 'high', '双目深度相机 (ZED)'),
    '046d': ('camera', 'high', 'USB 摄像头 (Logitech)'),
    '2bdf': ('camera', 'high', 'USB 相机 (海康)'),
    '15d1': ('lidar', 'high', '2D 激光雷达 (Hokuyo 北阳)'),
    '10c4': ('lidar', 'medium', '2D 激光雷达或高速串口 (CP210x，常见思岚/YDLIDAR)'),
    '0483': ('chassis', 'high', '机器人底盘下位机 (STM32 VCP)'),
    '2341': ('chassis', 'high', '机器人底盘下位机 (Arduino)'),
    '303a': ('chassis', 'medium', '底盘控制器 / MCU (ESP32)'),
    '2e8a': ('chassis', 'medium', '底盘控制器 / MCU (RP2040)'),
    '16c0': ('chassis', 'medium', '底盘控制器 (Teensy)'),
    '1d50': ('chassis', 'high', 'USB-CAN 底盘总线适配器 (CANable)'),
    '0c72': ('chassis', 'high', 'USB-CAN 底盘总线适配器 (PCAN)'),
    '1a86': ('serial', 'medium', 'USB 串口设备 (CH340/CH9102，可能是雷达、底盘或 IMU)'),
    '0403': ('serial', 'medium', '工业 USB 串口 (FTDI，可能是雷达、底盘或 IMU)'),
    '067b': ('serial', 'low', 'USB 串口桥接 (PL2303)'),
    '1546': ('gps', 'high', 'GPS / GNSS 卫星定位模块 (u-blox)'),
    '2639': ('imu', 'high', '工业 IMU 姿态传感器 (Xsens)'),
    '199b': ('imu', 'high', '工业 IMU 姿态传感器 (MicroStrain)'),
    '2886': ('audio', 'high', '麦克风阵列 / 语音模块 (ReSpeaker)'),
    '0d8c': ('audio', 'high', 'USB 声卡 / 扬声器（可用于熟人语音打招呼）'),
}

# Known I2C device names / addresses common on Jetson robots
KNOWN_I2C_DRIVERS = {
    'mpu6050': ('imu', 'MPU6050 6轴 IMU 姿态传感器'),
    'mpu9250': ('imu', 'MPU9250 9轴 IMU 姿态传感器'),
    'icm20948': ('imu', 'ICM20948 9轴 IMU'),
    'bno055': ('imu', 'BNO055 绝对姿态 IMU'),
    'pca9685': ('chassis', 'PCA9685 16路舵机/电机 PWM 驱动板'),
    'ina219': ('power', 'INA219 电池电压/电流监控模块'),
    'ina3221': ('power', 'INA3221 板载功耗监控'),
    'ssd1306': ('display', 'SSD1306 OLED 状态显示屏'),
    'imx219': ('camera', 'IMX219 CSI 摄像头模组'),
    'imx477': ('camera', 'IMX477 HQ CSI 摄像头模组'),
}


def _safe_glob(pattern: str) -> List[str]:
    try:
        return sorted(glob.glob(pattern))
    except Exception:
        return []


def _safe_access(path: str, mode: int) -> bool:
    try:
        return os.access(path, mode)
    except Exception:
        return False


def _read_text(path: str) -> str:
    try:
        with open(path, 'r', errors='ignore') as f:
            return f.read().strip()
    except Exception:
        return ''


def identify_usb_chipset(vid: str, pid: str = '') -> Tuple[str, str]:
    """Identify USB bridge/controller chipset name and usage note from VID/PID."""
    vid_l = (vid or '').strip().lower()
    pid_l = (pid or '').strip().lower()
    if (vid_l, pid_l) in USB_VID_PID_CHIPS:
        return USB_VID_PID_CHIPS[(vid_l, pid_l)]
    if vid_l in USB_VENDOR_CHIPS:
        return USB_VENDOR_CHIPS[vid_l]
    return '', ''


def classify_usb_device(vid: str, pid: str = '', product: str = '', manufacturer: str = '', b_class: str = '') -> Dict[str, str]:
    """Classify any USB device into a robotics role with confidence & Chinese guidance."""
    vid_l = (vid or '').strip().lower()
    pid_l = (pid or '').strip().lower()
    text = f'{manufacturer} {product}'.lower()

    # Keyword overrides first (very reliable for named products)
    if any(k in text for k in ('rplidar', 'slamtec', 'ydlidar', 'ldlidar', 'ld06', 'ld19', 'hokuyo', 'lidar')):
        return {'category': 'lidar', 'confidence': 'high', 'role_guess': f'2D 激光雷达 ({product or manufacturer})'}
    if any(k in text for k in ('realsense', 'orbbec', 'astra', 'webcam', 'camera', 'uvc', 'c920', 'c270', 'oak-d', 'zed')):
        return {'category': 'camera', 'confidence': 'high', 'role_guess': f'摄像头 / 深度相机 ({product or manufacturer})'}
    if any(k in text for k in ('witmotion', 'imu', 'mpu6050', 'bno055', 'xsens', 'gyro')):
        return {'category': 'imu', 'confidence': 'high', 'role_guess': f'IMU 姿态传感器 ({product or manufacturer})'}
    if any(k in text for k in ('gnss', 'gps', 'u-blox', 'ublox')):
        return {'category': 'gps', 'confidence': 'high', 'role_guess': f'GPS 定位模块 ({product or manufacturer})'}
    if any(k in text for k in ('canable', 'pcan', 'gs_usb', 'stm32', 'arduino', 'roboteq', 'odrive', 'vesc', 'wheeltec')):
        return {'category': 'chassis', 'confidence': 'high', 'role_guess': f'底盘控制器 / CAN ({product or manufacturer})'}
    if any(k in text for k in ('audio', 'speaker', 'microphone', 'respeaker', 'headset', 'sound')):
        return {'category': 'audio', 'confidence': 'high', 'role_guess': f'音频 / 语音播报设备 ({product or manufacturer})'}

    if vid_l in USB_VENDOR_CATEGORY:
        cat, conf, guess = USB_VENDOR_CATEGORY[vid_l]
        return {'category': cat, 'confidence': conf, 'role_guess': guess}

    if b_class == '0e':
        return {'category': 'camera', 'confidence': 'medium', 'role_guess': '标准 USB UVC 摄像头'}
    if b_class == '01':
        return {'category': 'audio', 'confidence': 'medium', 'role_guess': 'USB 音频设备（麦克风/扬声器）'}
    if b_class == '02':
        return {'category': 'serial', 'confidence': 'low', 'role_guess': 'USB CDC 串口设备（底盘/传感器）'}

    return {'category': 'unknown', 'confidence': 'low', 'role_guess': f'通用 USB 外设 ({product or vid_l or "未知"})'}


def _probe_usb_sysfs(sys_dev_path: str) -> Dict[str, str]:
    """Walk up sysfs parent directories from a device symlink to extract USB VID/PID/chipset."""
    result = {'vid': '', 'pid': '', 'manufacturer': '', 'product': '', 'chipset': '', 'note': ''}
    try:
        if not sys_dev_path or not os.path.exists(sys_dev_path):
            return result
        cur = os.path.realpath(sys_dev_path)
    except Exception:
        return result

    for _ in range(8):
        vid = _read_text(os.path.join(cur, 'idVendor')).lower()
        pid = _read_text(os.path.join(cur, 'idProduct')).lower()
        if vid and pid:
            prod = _read_text(os.path.join(cur, 'product'))
            mfg = _read_text(os.path.join(cur, 'manufacturer'))
            chipset, note = identify_usb_chipset(vid, pid)
            result.update({
                'vid': vid,
                'pid': pid,
                'manufacturer': mfg,
                'product': prod,
                'chipset': chipset,
                'note': note,
            })
            return result
        parent = os.path.dirname(cur)
        if not parent or parent == cur:
            break
        cur = parent
    return result


def _usb_info_for_tty(dev_path: str) -> Tuple[str, Dict[str, str]]:
    """Resolve USB vendor/product/chipset string for a /dev/tty* device."""
    empty = {'vid': '', 'pid': '', 'manufacturer': '', 'product': '', 'chipset': '', 'note': ''}
    try:
        real_dev = os.path.realpath(dev_path)
        dev_name = os.path.basename(real_dev)
    except Exception:
        dev_name = os.path.basename(dev_path)

    sys_dev = f'/sys/class/tty/{dev_name}/device'
    try:
        if not os.path.exists(sys_dev):
            return '内置串口 / UART', empty
    except Exception:
        return '内置串口 / UART', empty

    meta = _probe_usb_sysfs(sys_dev)
    if meta['vid'] and meta['pid']:
        label = f"{meta['manufacturer']} {meta['product']}".strip() or 'USB Serial'
        tag = ''
        if meta['chipset']:
            tag = f" [{meta['chipset']} - {meta['note']}]" if meta['note'] else f" [{meta['chipset']}]"
        return f"{label} ({meta['vid']}:{meta['pid']}){tag}", meta
    return '板载串口 / 平台设备', meta


def _parse_can_details(ip_output: str) -> Dict[str, Optional[object]]:
    """Parse bitrate and CAN controller state from `ip -details link show <canX>` output."""
    bitrate = None
    can_state = ''
    if ip_output:
        m_br = re.search(r'\bbitrate\s+(\d+)', ip_output)
        if m_br:
            try:
                bitrate = int(m_br.group(1))
            except ValueError:
                bitrate = None
        m_st = re.search(r'\bcan\s+state\s+([A-Z0-9_-]+)', ip_output)
        if m_st:
            can_state = m_st.group(1)
    return {'bitrate': bitrate, 'can_state': can_state}


def _probe_can_interface(cpath: str, run_fn=subprocess.run) -> Dict[str, object]:
    """Read SocketCAN operstate, controller state, and bitrate safely."""
    cname = os.path.basename(cpath)
    operstate = _read_text(os.path.join(cpath, 'operstate')) or 'unknown'
    carrier = _read_text(os.path.join(cpath, 'carrier'))
    details = {'bitrate': None, 'can_state': ''}

    try:
        res = run_fn(
            ['ip', '-details', 'link', 'show', cname],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=2,
        )
        if res.returncode == 0 and res.stdout:
            details = _parse_can_details(res.stdout)
    except Exception:
        pass

    bitrate = details['bitrate']
    can_state = details['can_state'] or operstate
    is_up = (operstate.lower() == 'up') or (can_state.upper() in ('ERROR-ACTIVE', 'ERROR-WARNING', 'UP'))
    if not is_up and carrier == '1' and operstate.lower() != 'down':
        is_up = True

    br_text = f'{bitrate // 1000} kbps' if isinstance(bitrate, int) and bitrate >= 1000 else (
        f'{bitrate} bps' if isinstance(bitrate, int) else '未知速率'
    )
    info = f'CAN 总线接口 (状态: {can_state}, 速率: {br_text})'
    status = f'已就绪 ({br_text})' if is_up else f'接口存在 ({can_state})'
    return {
        'device': cname,
        'type': 'SocketCAN',
        'info': info,
        'readable': True,
        'status': status,
        'state': operstate,
        'can_state': can_state,
        'bitrate': bitrate,
        'category': 'chassis',
        'role_guess': 'CAN 总线机器人底盘接口',
        'confidence': 'high' if is_up else 'medium',
        'fix_hint': '' if is_up else f'运行 sudo ip link set {cname} up type can bitrate 500000 启用 CAN',
    }


def sniff_cameras() -> List[Dict[str, object]]:
    cams = []
    for dev in _safe_glob('/dev/video*'):
        try:
            idx_m = re.search(r'video(\d+)$', dev)
            idx = int(idx_m.group(1)) if idx_m else -1
            name = _read_text(f'/sys/class/video4linux/video{idx}/name') or 'V4L2 Video Device'
            usb_meta = _probe_usb_sysfs(f'/sys/class/video4linux/video{idx}/device') if idx >= 0 else {
                'vid': '', 'pid': '', 'chipset': ''
            }
            readable = _safe_access(dev, os.R_OK)
            is_csi = any(k in name.lower() for k in ('vi-output', 'imx219', 'imx477', 'tegra-video'))
            bus = 'CSI' if is_csi else ('USB' if usb_meta.get('vid') else 'V4L2')
            cams.append({
                'device': dev,
                'index': idx,
                'name': name,
                'bus': bus,
                'readable': readable,
                'status': '可用' if readable else '无权限 (需加入 video 组)',
                'usb_vid': usb_meta.get('vid', ''),
                'usb_pid': usb_meta.get('pid', ''),
                'chipset': usb_meta.get('chipset', ''),
                'category': 'camera',
                'role_guess': f'{bus} 摄像头 ({name})',
                'confidence': 'high' if readable else 'medium',
                'fix_hint': '' if readable else '执行 sudo usermod -aG video $USER 并重新登录',
            })
        except Exception:
            continue
    return cams


def sniff_lidars() -> List[Dict[str, object]]:
    lidars = []
    candidates = sorted(set(
        _safe_glob('/dev/rplidar*') +
        _safe_glob('/dev/ydlidar*') +
        _safe_glob('/dev/ldlidar*') +
        _safe_glob('/dev/ttyUSB*') +
        _safe_glob('/dev/ttyACM*')
    ))
    for dev in candidates:
        try:
            readable = _safe_access(dev, os.R_OK | os.W_OK)
            info, meta = _usb_info_for_tty(dev)
            vid = meta.get('vid', '')
            pid = meta.get('pid', '')
            cls = classify_usb_device(vid, pid, meta.get('product', ''), meta.get('manufacturer', ''))
            # Suggest brand & baudrate
            brand_guess = 'rplidar'
            baud_guess = 115200
            low_dev = dev.lower()
            low_info = info.lower()
            if 'ydlidar' in low_dev or 'ydlidar' in low_info:
                brand_guess = 'ydlidar'
                baud_guess = 128000
            elif vid == '15d1' or 'hokuyo' in low_info:
                brand_guess = 'hokuyo'
                baud_guess = 115200
            elif 'ldlidar' in low_dev or 'ch9102' in low_info or 'ld19' in low_info or 'ld06' in low_info:
                brand_guess = 'ldlidar'
                baud_guess = 230400
            elif 'lds01' in low_dev or 'lfcd' in low_info:
                brand_guess = 'lds01'
                baud_guess = 230400
            elif 'rplidar' in low_dev or (vid == '10c4' and pid == 'ea60'):
                brand_guess = 'rplidar'
                baud_guess = 115200
            lidars.append({
                'device': dev,
                'info': info,
                'readable': readable,
                'status': '可读写' if readable else '无权限 (需 sudo chmod 666 或加入 dialout 组)',
                'usb_vid': vid,
                'usb_pid': pid,
                'chipset': meta.get('chipset', ''),
                'category': 'lidar' if ('lidar' in low_dev or cls['category'] == 'lidar') else cls['category'],
                'role_guess': '2D 激光雷达 (专用设备名)' if 'lidar' in low_dev else cls['role_guess'],
                'confidence': 'high' if ('lidar' in low_dev or cls['category'] == 'lidar') else cls['confidence'],
                'recommended_brand': brand_guess,
                'recommended_baudrate': baud_guess,
                'fix_hint': '' if readable else f'执行 sudo chmod 666 {dev} 或 sudo usermod -aG dialout $USER',
            })
        except Exception:
            continue
    return lidars


def sniff_chassis() -> List[Dict[str, object]]:
    ports = []
    # SocketCAN interfaces (can0, can1, ...)
    for cpath in _safe_glob('/sys/class/net/can*'):
        try:
            ports.append(_probe_can_interface(cpath))
        except Exception:
            continue
    # Onboard Jetson UART & USB Serial ports
    serial_devs = sorted(set(
        _safe_glob('/dev/ttyTHS*') +
        _safe_glob('/dev/ttyUSB*') +
        _safe_glob('/dev/ttyACM*')
    ))
    for dev in serial_devs:
        try:
            readable = _safe_access(dev, os.R_OK | os.W_OK)
            info, meta = _usb_info_for_tty(dev)
            vid = meta.get('vid', '')
            pid = meta.get('pid', '')
            cls = classify_usb_device(vid, pid, meta.get('product', ''), meta.get('manufacturer', ''))
            is_ths = os.path.basename(dev).startswith('ttyTHS')
            ports.append({
                'device': dev,
                'type': 'UART/Serial',
                'info': info,
                'readable': readable,
                'status': '可读写' if readable else '无权限 (dialout)',
                'usb_vid': vid,
                'usb_pid': pid,
                'chipset': meta.get('chipset', ''),
                'category': 'chassis' if (is_ths or cls['category'] == 'chassis') else cls['category'],
                'role_guess': 'Jetson 板载 40-pin UART（可直接接 STM32 底盘）' if is_ths else cls['role_guess'],
                'confidence': 'high' if (is_ths or cls['category'] == 'chassis') else cls['confidence'],
                'fix_hint': '' if readable else f'执行 sudo chmod 666 {dev} 或 sudo usermod -aG dialout $USER',
            })
        except Exception:
            continue
    return ports


def sniff_usb_devices(usb_root: str = '/sys/bus/usb/devices') -> List[Dict[str, object]]:
    """Universal USB bus scan: lists every non-hub USB peripheral with robotics role guess."""
    devices = []
    if not os.path.isdir(usb_root):
        return devices
    for entry in sorted(os.listdir(usb_root)):
        dpath = os.path.join(usb_root, entry)
        vid = _read_text(os.path.join(dpath, 'idVendor')).lower()
        pid = _read_text(os.path.join(dpath, 'idProduct')).lower()
        if not vid or not pid:
            continue
        # Skip Linux Foundation root hubs (1d6b:*) and pure USB hubs (class 09)
        b_class = _read_text(os.path.join(dpath, 'bDeviceClass')).lower()
        if vid == '1d6b' or b_class == '09':
            continue
        product = _read_text(os.path.join(dpath, 'product'))
        manufacturer = _read_text(os.path.join(dpath, 'manufacturer'))
        serial_no = _read_text(os.path.join(dpath, 'serial'))
        chipset, note = identify_usb_chipset(vid, pid)
        cls = classify_usb_device(vid, pid, product, manufacturer, b_class)
        devices.append({
            'bus_id': entry,
            'vid': vid,
            'pid': pid,
            'vid_pid': f'{vid}:{pid}',
            'manufacturer': manufacturer,
            'product': product or chipset or f'USB Device {vid}:{pid}',
            'serial': serial_no,
            'chipset': chipset,
            'note': note,
            'category': cls['category'],
            'confidence': cls['confidence'],
            'role_guess': cls['role_guess'],
        })
    return devices


def sniff_audio_devices(asound_cards_path: str = '/proc/asound/cards') -> List[Dict[str, object]]:
    """Detect audio output/input cards (useful for voice greeting when recognizing familiar faces)."""
    cards = []
    raw = _read_text(asound_cards_path)
    if not raw:
        return cards
    for line in raw.splitlines():
        m = re.match(r'^\s*(\d+)\s+\[([^\]]+)\]:\s*(.+)$', line)
        if m:
            idx, short_name, desc = int(m.group(1)), m.group(2).strip(), m.group(3).strip()
            cards.append({
                'device': f'hw:{idx},0',
                'card_index': idx,
                'name': short_name,
                'info': desc,
                'category': 'audio',
                'role_guess': '音频设备（可用于熟人语音打招呼 / 麦克风）',
                'readable': True,
                'status': '已就绪',
            })
    return cards


def sniff_i2c_devices(i2c_sys_root: str = '/sys/bus/i2c/devices') -> List[Dict[str, object]]:
    """Detect I2C buses and known robotics I2C chips (IMU, PCA9685 PWM, OLED, CSI cam)."""
    found = []
    buses = _safe_glob('/dev/i2c-*')
    for bdev in buses:
        readable = _safe_access(bdev, os.R_OK | os.W_OK)
        found.append({
            'device': bdev,
            'type': 'I2C Bus',
            'info': 'I2C 传感器总线（可接 IMU / 舵机板 / OLED）',
            'category': 'i2c',
            'role_guess': 'I2C 总线接口',
            'readable': readable,
            'status': '可读写' if readable else '无权限 (i2c 组)',
        })
    if os.path.isdir(i2c_sys_root):
        for entry in sorted(os.listdir(i2c_sys_root)):
            if '-' not in entry or entry.startswith('i2c-'):
                continue
            name = _read_text(os.path.join(i2c_sys_root, entry, 'name')).lower()
            for key, (cat, desc) in KNOWN_I2C_DRIVERS.items():
                if key in name:
                    found.append({
                        'device': f'i2c:{entry}',
                        'type': 'I2C Chip',
                        'name': name,
                        'info': desc,
                        'category': cat,
                        'role_guess': desc,
                        'readable': True,
                        'status': '驱动已加载',
                    })
                    break
    return found


def sniff_network_interfaces(run_fn=subprocess.run) -> List[Dict[str, object]]:
    """List active IPv4 network interfaces (for Ethernet LiDAR like Livox/Leishen or RTSP IP cameras)."""
    ifaces = []
    try:
        res = run_fn(
            ['ip', '-o', '-4', 'addr', 'show'],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=2,
        )
        if res.returncode == 0 and res.stdout:
            for line in res.stdout.splitlines():
                m = re.match(r'^\d+:\s+(\S+)\s+inet\s+(\d+\.\d+\.\d+\.\d+/\d+)', line.strip())
                if not m:
                    continue
                ifname, cidr = m.group(1), m.group(2)
                if ifname == 'lo' or ifname.startswith('docker') or ifname.startswith('veth'):
                    continue
                is_eth = ifname.startswith(('eth', 'en'))
                ifaces.append({
                    'device': ifname,
                    'ip': cidr,
                    'type': 'Ethernet' if is_eth else 'Wi-Fi',
                    'category': 'network',
                    'info': f'IPv4 {cidr}',
                    'role_guess': '有线网口（可接网口雷达如 Livox Mid-360 / 镭神 或 RTSP 相机）' if is_eth else '无线网络（Web 控制台访问 / RTSP 相机）',
                    'readable': True,
                    'status': '在线',
                })
    except Exception:
        pass
    return ifaces


def sniff_extra_sensors() -> Dict[str, List[Dict[str, object]]]:
    """Probe extra robotics peripherals: audio, I2C, network (Ethernet LiDAR/RTSP), GPIO/SPI."""
    gpio_spi = []
    for dev in _safe_glob('/dev/spidev*') + _safe_glob('/dev/gpiochip*'):
        readable = _safe_access(dev, os.R_OK | os.W_OK)
        is_spi = 'spidev' in dev
        gpio_spi.append({
            'device': dev,
            'type': 'SPI' if is_spi else 'GPIO',
            'category': 'gpio_spi',
            'info': 'SPI 高速传感器接口' if is_spi else '40-pin GPIO 数字接口（超声波/急停开关/继电器）',
            'role_guess': 'SPI 接口' if is_spi else 'GPIO 接口',
            'readable': readable,
            'status': '可用' if readable else '需 gpio/spi 权限',
        })
    return {
        'audio': sniff_audio_devices(),
        'i2c': sniff_i2c_devices(),
        'network': sniff_network_interfaces(),
        'gpio_spi': gpio_spi,
    }


def recommend_config(report: Dict[str, Any]) -> Dict[str, Any]:
    """Auto-select the most likely Camera, LiDAR, and Chassis configuration with plain-Chinese explanations."""
    cams = report.get('cameras') or []
    lidars = report.get('lidars') or []
    chassis = report.get('chassis') or []

    rec: Dict[str, Any] = {
        'camera': None,
        'lidar': None,
        'chassis': None,
        'reasons': [],
    }

    # 1. Best camera: prefer readable USB/CSI camera with lowest index
    if cams:
        best_cam = sorted(cams, key=lambda c: (not c.get('readable', False), c.get('index', 999)))[0]
        rec['camera'] = {
            'device': best_cam['device'],
            'width': 640,
            'height': 480,
            'fps': 15,
        }
        rec['reasons'].append(f"摄像头推荐 {best_cam['device']}（{best_cam.get('name', 'V4L2')}）")

    # 2. Best LiDAR: prefer /dev/rplidar* or CP210x (10c4) or high-confidence lidar
    used_lidar_dev = ''
    if lidars:
        def _lidar_score(item):
            score = 0
            dev = str(item.get('device', ''))
            if 'lidar' in dev.lower():
                score += 100
            if item.get('category') == 'lidar':
                score += 50
            if item.get('usb_vid') == '10c4':
                score += 40
            if item.get('readable'):
                score += 20
            return -score
        best_lidar = sorted(lidars, key=_lidar_score)[0]
        used_lidar_dev = str(best_lidar['device'])
        rec['lidar'] = {
            'port': used_lidar_dev,
            'brand': best_lidar.get('recommended_brand', 'rplidar'),
            'baudrate': best_lidar.get('recommended_baudrate', 115200),
        }
        rec['reasons'].append(f"激光雷达推荐 {used_lidar_dev}（{best_lidar.get('role_guess') or best_lidar.get('info')}）")

    # 3. Best Chassis: prefer SocketCAN, then STM32/Arduino/ttyTHS, avoiding the port already picked for LiDAR
    if chassis:
        def _chassis_score(item):
            score = 0
            dev = str(item.get('device', ''))
            if dev == used_lidar_dev:
                score -= 80
            if item.get('type') == 'SocketCAN':
                score += 90
            if item.get('usb_vid') in ('0483', '2341', '303a', '1d50', '0c72'):
                score += 70
            if os.path.basename(dev).startswith('ttyTHS'):
                score += 50
            if item.get('readable'):
                score += 20
            return -score
        best_ch = sorted(chassis, key=_chassis_score)[0]
        proto = 'can' if best_ch.get('type') == 'SocketCAN' else 'uart'
        rec['chassis'] = {
            'port': best_ch['device'],
            'protocol': proto,
            'baudrate': 115200,
        }
        rec['reasons'].append(f"底盘控制推荐 {best_ch['device']}（协议: {proto.upper()}，{best_ch.get('role_guess') or best_ch.get('info')}）")

    return rec


def _extract_snapshot_keys(snap: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """Flatten a sniff_all() snapshot into unique device keys for plug-in diffing."""
    items: Dict[str, Dict[str, Any]] = {}
    for c in snap.get('cameras') or []:
        items[f"camera:{c.get('device')}"] = {
            'kind': 'camera', 'device': c.get('device'),
            'label': c.get('name') or c.get('device'),
            'role_guess': c.get('role_guess', '摄像头'),
            'suggested_target': 'camera', 'raw': c,
        }
    for l in snap.get('lidars') or []:
        items[f"serial:{l.get('device')}"] = {
            'kind': 'serial', 'device': l.get('device'),
            'label': l.get('info') or l.get('device'),
            'role_guess': l.get('role_guess', '串口设备（雷达/底盘/IMU）'),
            'suggested_target': 'lidar' if l.get('category') == 'lidar' else 'chassis', 'raw': l,
        }
    for ch in snap.get('chassis') or []:
        key = f"can:{ch.get('device')}" if ch.get('type') == 'SocketCAN' else f"serial:{ch.get('device')}"
        if key not in items:
            items[key] = {
                'kind': 'can' if ch.get('type') == 'SocketCAN' else 'serial',
                'device': ch.get('device'),
                'label': ch.get('info') or ch.get('device'),
                'role_guess': ch.get('role_guess', '底盘接口'),
                'suggested_target': 'chassis', 'raw': ch,
            }
    for u in snap.get('usb_devices') or []:
        key = f"usb:{u.get('bus_id')}:{u.get('vid_pid')}"
        items[key] = {
            'kind': 'usb', 'device': u.get('vid_pid'),
            'label': f"{u.get('product')} ({u.get('vid_pid')})",
            'role_guess': u.get('role_guess', 'USB 外设'),
            'suggested_target': u.get('category') if u.get('category') in ('camera', 'lidar', 'chassis') else 'extra',
            'raw': u,
        }
    return items


def diff_snapshots(before: Dict[str, Any], after: Dict[str, Any]) -> Dict[str, Any]:
    """Compare two sniff_all() snapshots to pinpoint newly plugged-in or unplugged sensors."""
    b_map = _extract_snapshot_keys(before or {})
    a_map = _extract_snapshot_keys(after or {})
    added = [a_map[k] for k in sorted(a_map.keys()) if k not in b_map]
    removed = [b_map[k] for k in sorted(b_map.keys()) if k not in a_map]

    if added:
        names = ', '.join(f"{x['device']} ({x['role_guess']})" for x in added[:4])
        summary = f"检测到 {len(added)} 个新插入设备：{names}"
    elif removed:
        summary = f"未检测到新插入设备，但有 {len(removed)} 个设备已拔出"
    else:
        summary = "未检测到设备变化（请确认传感器已插紧、供电正常，或换一个 USB 口再试）"

    return {
        'added': added,
        'removed': removed,
        'summary': summary,
    }


def generate_ai_prompt(report: Dict[str, Any], hw_config: Optional[Dict[str, Any]] = None, user_goal: str = '') -> str:
    """
    Generate a ready-to-paste Markdown prompt for Vibe Coders (Cursor / Claude / ChatGPT).
    Contains live detected hardware, ROS 2 topic contracts, and exact driver file paths.
    """
    cams = report.get('cameras') or []
    lidars = report.get('lidars') or []
    chassis = report.get('chassis') or []
    usb = report.get('usb_devices') or []
    extra = report.get('extra_sensors') or {}
    rec = report.get('recommended_config') or {}

    goal = (user_goal or '').strip() or '帮我把下面探测到的真实传感器接入 YardBot 系统，并保证 Web 控制台可直接建图、避障巡逻与人脸打招呼。'

    lines = [
        '# YardBot 真机传感器集成求助包（自动探测生成）',
        '',
        '## 我的目标',
        goal,
        '',
        '## 1. 当前 Jetson 探测到的真实硬件',
        f'- **摄像头 ({len(cams)})**: ' + ('; '.join(f"`{c['device']}` ({c.get('name')}, {c.get('status')})" for c in cams) if cams else '暂未检测到 `/dev/video*`'),
        f'- **串口/雷达 ({len(lidars)})**: ' + ('; '.join(f"`{l['device']}` ({l.get('info')}, {l.get('status')})" for l in lidars) if lidars else '暂未检测到 `/dev/ttyUSB*` 或 `/dev/ttyACM*`'),
        f'- **底盘接口 ({len(chassis)})**: ' + ('; '.join(f"`{c['device']}` [{c.get('type')}] ({c.get('info')}, {c.get('status')})" for c in chassis) if chassis else '暂未检测到 CAN / UART'),
        f'- **USB 外设 ({len(usb)})**: ' + ('; '.join(f"`{u['vid_pid']}` {u.get('product')} -> {u.get('role_guess')}" for u in usb) if usb else '无额外 USB 外设'),
        f'- **音频设备 ({len(extra.get("audio", []))})**: ' + ('; '.join(f"`{a['device']}` {a.get('info')}" for a in extra.get('audio', [])) if extra.get('audio') else '无'),
        f'- **网络接口 ({len(extra.get("network", []))})**: ' + ('; '.join(f"`{n['device']}` {n.get('ip')}" for n in extra.get('network', [])) if extra.get('network') else '无'),
        f'- **I2C 设备 ({len(extra.get("i2c", []))})**: ' + ('; '.join(f"`{i['device']}` {i.get('info')}" for i in extra.get('i2c', [])[:8]) if extra.get('i2c') else '无'),
        '',
        '## 2. 系统自动推荐配置',
        '```json',
        json.dumps(rec, ensure_ascii=False, indent=2),
        '```',
    ]

    if hw_config:
        lines += [
            '',
            '## 3. 当前已保存的 `hardware_config.json`',
            '```json',
            json.dumps(hw_config, ensure_ascii=False, indent=2),
            '```',
        ]

    lines += [
        '',
        '## 4. 项目关键文件与 ROS 2 话题契约（请严格遵守）',
        '- 摄像头驱动：`src/hardware_drivers/camera_driver.py` → 发布 `/camera/image_raw` (`sensor_msgs/Image`)',
        '- 激光雷达驱动：`src/hardware_drivers/lidar_driver.py` → 发布 `/scan` (`sensor_msgs/LaserScan`, `frame_id=laser_link`)',
        '- 底盘驱动：`src/hardware_drivers/chassis_driver.py` → 订阅 `/cmd_vel` (`geometry_msgs/Twist`)，发布 `/odom` (`nav_msgs/Odometry`) + TF (`odom -> base_footprint`)',
        '- 万能探测器：`src/hardware_drivers/hardware_sniffer.py`',
        '- Web 控制台后端：`src/yardbot_web/server.py`（所有驱动通过 `/api/hardware/*` 启停）',
        '- 单元测试：`python3 -m unittest discover -s tests -v`（改完请跑通所有测试）',
        '',
        '请根据我上面插好的硬件，告诉我：1）应该选哪个端口和协议；2）如需修改驱动协议（例如底盘串口帧格式或雷达型号），请直接帮我修改对应文件并给出验证命令。',
    ]
    return '\n'.join(lines)


def sniff_all() -> Dict[str, Any]:
    cameras = sniff_cameras()
    lidars = sniff_lidars()
    chassis = sniff_chassis()
    usb_devices = sniff_usb_devices()
    extra_sensors = sniff_extra_sensors()

    report: Dict[str, Any] = {
        'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
        'cameras': cameras,
        'lidars': lidars,
        'chassis': chassis,
        'usb_devices': usb_devices,
        'extra_sensors': extra_sensors,
    }
    report['recommended_config'] = recommend_config(report)

    unreadable = [
        item.get('device')
        for item in (cameras + lidars + chassis)
        if item.get('readable') is False
    ]
    report['summary'] = {
        'cameras_count': len(cameras),
        'lidars_count': len(lidars),
        'chassis_count': len(chassis),
        'usb_count': len(usb_devices),
        'audio_count': len(extra_sensors.get('audio', [])),
        'i2c_count': len(extra_sensors.get('i2c', [])),
        'network_count': len(extra_sensors.get('network', [])),
        'permission_issues': unreadable,
    }
    return report


def _print_pretty(report: Dict[str, Any]):
    s = report.get('summary', {})
    print('=== YardBot 万能传感器探测报告 ===')
    print(f"时间: {report.get('timestamp')} | 摄像头: {s.get('cameras_count', 0)} | 串口/雷达: {s.get('lidars_count', 0)} | 底盘: {s.get('chassis_count', 0)} | USB: {s.get('usb_count', 0)}")
    for title, key in [('1. 摄像头', 'cameras'), ('2. 激光雷达/串口', 'lidars'), ('3. 底盘接口', 'chassis')]:
        print(f'\n[{title}]')
        items = report.get(key) or []
        if not items:
            print('  (未检测到)')
        for it in items:
            print(f"  - {it.get('device')}: {it.get('role_guess') or it.get('info') or it.get('name')} | {it.get('status')}")
    rec = report.get('recommended_config') or {}
    if rec.get('reasons'):
        print('\n[智能推荐配置]')
        for r in rec['reasons']:
            print(f'  * {r}')
    if s.get('permission_issues'):
        print('\n[权限提醒] 以下设备无读写权限，请执行: sudo usermod -aG dialout,video $USER')
        print('  ', ', '.join(s['permission_issues']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='YardBot Universal Hardware & Sensor Sniffer')
    parser.add_argument('--pretty', action='store_true', help='以中文可读格式打印探测报告')
    parser.add_argument('--ai-prompt', action='store_true', help='生成可直接粘贴给 Cursor/ChatGPT 的硬件诊断提示词')
    parser.add_argument('--goal', default='', help='配合 --ai-prompt 使用，描述你想接入什么传感器')
    args = parser.parse_args()

    data = sniff_all()
    if args.ai_prompt:
        print(generate_ai_prompt(data, user_goal=args.goal))
    elif args.pretty:
        _print_pretty(data)
    else:
        print(json.dumps(data, ensure_ascii=False, indent=2))
