#!/usr/bin/env python3
"""
Hardware Sniffer for Jetson / Linux ROS 2 Robots.
Probes 3 real-hardware subsystems:
  1. Cameras  (/dev/video* + V4L2 names + USB chipset info)
  2. LiDARs   (/dev/ttyUSB*, /dev/ttyACM*, /dev/rplidar*, USB chipset info)
  3. Chassis  (/dev/ttyTHS*, /dev/ttyUSB*, SocketCAN can0/can1 with bitrate/state)

Fault-tolerant: missing /sys paths or system tools never raise uncaught exceptions.
"""
import glob
import json
import os
import re
import subprocess
from typing import Dict, List, Optional, Tuple


USB_VENDOR_CHIPS = {
    '10c4': ('CP210x', '常见思岚/YDLIDAR'),
    '1a86': ('CH340/CH341', '常见底盘/雷达'),
    '0403': ('FTDI', '工业串口'),
    '067b': ('PL2303', 'USB 串口桥接'),
    '0483': ('STM32 VCP', '常见底盘下位机'),
    '2341': ('Arduino', '常见底盘下位机'),
    '303a': ('ESP32', 'MCU 串口'),
    '2e8a': ('RP2040/Pico', 'MCU 串口'),
    '8086': ('Intel RealSense', '深度相机'),
    '2bc5': ('Orbbec', '奥比中光深度相机'),
    '046d': ('Logitech', 'USB 摄像头'),
}

USB_VID_PID_CHIPS = {
    ('10c4', 'ea60'): ('CP2102/CP210x', '常见思岚 RPLIDAR / YDLIDAR'),
    ('1a86', '7523'): ('CH340', '常见底盘/雷达'),
    ('1a86', '55d4'): ('CH9102', '高速 USB 串口'),
    ('0403', '6001'): ('FT232R', '工业串口'),
    ('0483', '5740'): ('STM32 Virtual COM', '底盘下位机'),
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
            cams.append({
                'device': dev,
                'index': idx,
                'name': name,
                'readable': readable,
                'status': '可用' if readable else '无权限 (需加入 video 组)',
                'usb_vid': usb_meta.get('vid', ''),
                'usb_pid': usb_meta.get('pid', ''),
                'chipset': usb_meta.get('chipset', ''),
            })
        except Exception:
            continue
    return cams


def sniff_lidars() -> List[Dict[str, object]]:
    lidars = []
    candidates = sorted(set(
        _safe_glob('/dev/rplidar*') +
        _safe_glob('/dev/ydlidar*') +
        _safe_glob('/dev/ttyUSB*') +
        _safe_glob('/dev/ttyACM*')
    ))
    for dev in candidates:
        try:
            readable = _safe_access(dev, os.R_OK | os.W_OK)
            info, meta = _usb_info_for_tty(dev)
            lidars.append({
                'device': dev,
                'info': info,
                'readable': readable,
                'status': '可读写' if readable else '无权限 (需 sudo chmod 666 或加入 dialout 组)',
                'usb_vid': meta.get('vid', ''),
                'usb_pid': meta.get('pid', ''),
                'chipset': meta.get('chipset', ''),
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
            ports.append({
                'device': dev,
                'type': 'UART/Serial',
                'info': info,
                'readable': readable,
                'status': '可读写' if readable else '无权限 (dialout)',
                'usb_vid': meta.get('vid', ''),
                'usb_pid': meta.get('pid', ''),
                'chipset': meta.get('chipset', ''),
            })
        except Exception:
            continue
    return ports


def sniff_all() -> Dict[str, List[Dict[str, object]]]:
    return {
        'cameras': sniff_cameras(),
        'lidars': sniff_lidars(),
        'chassis': sniff_chassis(),
    }


if __name__ == '__main__':
    print(json.dumps(sniff_all(), ensure_ascii=False, indent=2))
