#!/usr/bin/env python3
"""
YardBot Console — Unified HTTP Web Server + ROS 2 Bridge + Sensor Prober + Nav2 Patrol + Face Enrollment/Greeting.
Runs on Jetson (default 0.0.0.0:8080). Supports both Simulation (Gazebo) and Physical World (Real Sensors).
"""
import asyncio
import base64
import glob
import io
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.parse
import zipfile
from collections import deque
from typing import Any, Dict, List, Optional, Tuple
import urllib.request
import urllib.error

import cv2
import numpy as np
import yaml
from PIL import Image as PILImage
from fastapi import APIRouter, FastAPI, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
import uvicorn

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import ComputePathToPose, FollowPath
from sensor_msgs.msg import Image, LaserScan, Imu
from std_msgs.msg import String


BASE_DIR = os.path.dirname(os.path.abspath(__file__))
FRONTEND_DIST_DIR = os.path.join(BASE_DIR, 'frontend', 'dist')
STATIC_DIR = os.path.join(BASE_DIR, 'static')
FRONTEND_DEV_URL = os.environ.get('YARDBOT_FRONTEND_DEV_URL', '').rstrip('/')
WS_DIR = os.environ.get('YARDBOT_WS_DIR', '/home/jetson/ros2_slam_ws')
HW_DIR = os.path.join(os.path.dirname(BASE_DIR), 'hardware_drivers')
if not os.path.isdir(HW_DIR):
    HW_DIR = os.path.join(WS_DIR, 'hardware_drivers')
if HW_DIR not in sys.path:
    sys.path.insert(0, HW_DIR)
try:
    import hardware_sniffer
except Exception:
    hardware_sniffer = None
MAPS_DIR = os.path.join(WS_DIR, 'maps')
FACES_DIR = os.path.join(WS_DIR, 'known_faces')
EVENT_SNAP_DIR = os.path.join(WS_DIR, 'event_snapshots')
EVENT_SNAP_META = os.path.join(EVENT_SNAP_DIR, 'snapshots.json')
EVENT_SNAP_MAX = 30
ROUTES_FILE = os.path.join(WS_DIR, 'saved_routes.json')
FACES_META_FILE = os.path.join(FACES_DIR, 'faces_meta.json')
HW_CONFIG_FILE = os.path.join(WS_DIR, 'hardware_config.json')
ALERTS_CONFIG_FILE = os.path.join(WS_DIR, 'alerts_config.json')

os.makedirs(MAPS_DIR, exist_ok=True)
os.makedirs(FACES_DIR, exist_ok=True)
os.makedirs(EVENT_SNAP_DIR, exist_ok=True)

HW_TARGETS = ('camera', 'lidar', 'chassis')
LOG_TARGETS = ('camera', 'lidar', 'chassis', 'stack')
DEFAULT_HW_CONFIG = {
    'camera': {'enabled': True, 'camera_type': 'usb_v4l2', 'device': '/dev/video0', 'rtsp_url': '', 'sensor_id': 0, 'flip_method': 0, 'width': 640, 'height': 480, 'fps': 15},
    'lidar': {'enabled': True, 'brand': 'rplidar', 'port': '/dev/ttyUSB0', 'baudrate': 115200},
    'chassis': {'enabled': True, 'protocol': 'uart', 'port': '/dev/ttyTHS0', 'baudrate': 115200},
}
DEFAULT_ALERTS_CONFIG = {
    'webhook_enabled': False,
    'webhook_url': '',
    'schedule_enabled': False,
    'schedule_interval_min': 30,
    'schedule_waypoints': [],
}
_HW_CONFIG_LOCK = threading.Lock()
_ALERTS_CONFIG_LOCK = threading.Lock()
_EVENT_SNAP_LOCK = threading.Lock()
_EVENT_SNAP_SEQ = 0
_SNIFF_BASELINE_LOCK = threading.Lock()
_SNIFF_BASELINE = None
_LAST_SCHEDULED_PATROL_TS = 0.0


def _default_hw_config_copy() -> dict:
    return {k: dict(v) for k, v in DEFAULT_HW_CONFIG.items()}


def load_hw_config(config_file: str = None) -> dict:
    """Thread-safe load of persisted hardware driver configuration merged with defaults."""
    path = config_file or HW_CONFIG_FILE
    cfg = _default_hw_config_copy()
    with _HW_CONFIG_LOCK:
        if os.path.exists(path):
            try:
                with open(path, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                if isinstance(raw, dict):
                    for t in HW_TARGETS:
                        if isinstance(raw.get(t), dict):
                            cfg[t].update(raw[t])
            except Exception:
                pass
    return cfg


def save_hw_config(new_cfg: dict, config_file: str = None) -> dict:
    """Thread-safe merge & persist of hardware driver configuration to JSON."""
    path = config_file or HW_CONFIG_FILE
    cfg = load_hw_config(path)
    if isinstance(new_cfg, dict):
        src = new_cfg.get('config') if isinstance(new_cfg.get('config'), dict) else new_cfg
        for t in HW_TARGETS:
            if isinstance(src.get(t), dict):
                cleaned = {k: v for k, v in src[t].items() if k != 'target'}
                cfg[t].update(cleaned)
    with _HW_CONFIG_LOCK:
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        tmp_path = f'{path}.tmp.{os.getpid()}.{threading.get_ident()}'
        try:
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(cfg, f, ensure_ascii=False, indent=2)
            os.replace(tmp_path, path)
        except Exception:
            try:
                if os.path.exists(tmp_path):
                    os.remove(tmp_path)
            except Exception:
                pass
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(cfg, f, ensure_ascii=False, indent=2)
    return cfg


def update_hw_target_config(target: str, target_cfg: dict, config_file: str = None) -> dict:
    """Persist configuration for a single hardware target (camera/lidar/chassis)."""
    if target not in HW_TARGETS:
        return load_hw_config(config_file)
    cleaned = {k: v for k, v in (target_cfg or {}).items() if k != 'target'}
    return save_hw_config({target: cleaned}, config_file=config_file)


def _default_alerts_config_copy() -> Dict[str, Any]:
    return {
        'webhook_enabled': False,
        'webhook_url': '',
        'schedule_enabled': False,
        'schedule_interval_min': 30,
        'schedule_waypoints': [],
    }


def load_alerts_config(config_file: str = None) -> Dict[str, Any]:
    """Thread-safe load of persisted alerts & scheduled patrol configuration."""
    path = config_file or ALERTS_CONFIG_FILE
    cfg = _default_alerts_config_copy()
    with _ALERTS_CONFIG_LOCK:
        if os.path.exists(path):
            try:
                with open(path, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                if isinstance(raw, dict):
                    if 'webhook_enabled' in raw:
                        cfg['webhook_enabled'] = bool(raw['webhook_enabled'])
                    if 'webhook_url' in raw:
                        cfg['webhook_url'] = str(raw['webhook_url'] or '').strip()
                    if 'schedule_enabled' in raw:
                        cfg['schedule_enabled'] = bool(raw['schedule_enabled'])
                    if 'schedule_interval_min' in raw:
                        try:
                            cfg['schedule_interval_min'] = max(1, int(raw['schedule_interval_min']))
                        except (TypeError, ValueError):
                            pass
                    if isinstance(raw.get('schedule_waypoints'), list):
                        cfg['schedule_waypoints'] = list(raw['schedule_waypoints'])
            except Exception:
                pass
    return cfg


def save_alerts_config(new_cfg: Dict[str, Any], config_file: str = None) -> Dict[str, Any]:
    """Thread-safe merge & persist of alerts & scheduled patrol configuration."""
    path = config_file or ALERTS_CONFIG_FILE
    cfg = load_alerts_config(path)
    if isinstance(new_cfg, dict):
        src = new_cfg.get('config') if isinstance(new_cfg.get('config'), dict) else new_cfg
        if 'webhook_enabled' in src:
            cfg['webhook_enabled'] = bool(src['webhook_enabled'])
        if 'webhook_url' in src:
            cfg['webhook_url'] = str(src['webhook_url'] or '').strip()
        if 'schedule_enabled' in src:
            cfg['schedule_enabled'] = bool(src['schedule_enabled'])
        if 'schedule_interval_min' in src:
            try:
                cfg['schedule_interval_min'] = max(1, int(src['schedule_interval_min']))
            except (TypeError, ValueError):
                pass
        if 'schedule_waypoints' in src and isinstance(src['schedule_waypoints'], list):
            cfg['schedule_waypoints'] = list(src['schedule_waypoints'])
    with _ALERTS_CONFIG_LOCK:
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        tmp_path = f'{path}.tmp.{os.getpid()}.{threading.get_ident()}'
        try:
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(cfg, f, ensure_ascii=False, indent=2)
            os.replace(tmp_path, path)
        except Exception:
            try:
                if os.path.exists(tmp_path):
                    os.remove(tmp_path)
            except Exception:
                pass
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(cfg, f, ensure_ascii=False, indent=2)
    return cfg


def detect_tts_engine() -> Optional[str]:
    """Detect available offline TTS command in priority order."""
    for cmd in ('espeak-ng', 'espeak', 'spd-say'):
        if shutil.which(cmd):
            return cmd
    return None


def speak_text_async(text: str) -> Optional[str]:
    """Non-blocking offline TTS playback; silently skips if no engine is installed."""
    engine = detect_tts_engine()
    if not engine:
        return None
    clean_text = str(text or '').strip()
    if not clean_text:
        return engine
    if engine in ('espeak-ng', 'espeak'):
        cmd = [engine, '-v', 'zh', clean_text]
    else:
        cmd = [engine, '-l', 'zh', clean_text]
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        def _reap(p):
            try:
                p.wait(timeout=15)
            except Exception:
                pass

        threading.Thread(target=_reap, args=(proc,), daemon=True).start()
    except Exception:
        return None
    return engine


def send_stranger_webhook_async(evt: Dict[str, Any], config_file: str = None) -> bool:
    """Fire-and-forget JSON webhook POST for stranger detection (DingTalk/WeCom/generic compatible)."""
    cfg = load_alerts_config(config_file)
    url = (cfg.get('webhook_url') or '').strip()
    if not cfg.get('webhook_enabled') or not url:
        return False

    content = f"[YardBot 陌生人告警] {evt.get('message', '检测到陌生访客')} ({evt.get('time', time.strftime('%H:%M:%S'))})"
    payload = {
        'msgtype': 'text',
        'text': {'content': content},
        'event': evt,
    }
    raw_body = json.dumps(payload, ensure_ascii=False).encode('utf-8')

    def _post():
        try:
            req = urllib.request.Request(
                url,
                data=raw_body,
                headers={'Content-Type': 'application/json; charset=utf-8'},
                method='POST',
            )
            with urllib.request.urlopen(req, timeout=3):
                pass
        except Exception:
            pass

    threading.Thread(target=_post, daemon=True).start()
    return True


def get_log_path(target: str):
    """Map a validated log target name to its /tmp log file path."""
    if not isinstance(target, str):
        return None
    clean = os.path.basename(target.strip())
    if clean != target.strip() or clean not in LOG_TARGETS:
        return None
    if clean == 'stack':
        return '/tmp/yardbot_stack.log'
    return f'/tmp/yardbot_hw_{clean}.log'


def read_tail_lines(filepath: str, max_lines: int = 80) -> list:
    """Safely read the last max_lines lines of a log file; returns [] if missing or unreadable."""
    if not filepath or not os.path.isfile(filepath):
        return []
    limit = max(1, min(int(max_lines), 500))
    try:
        with open(filepath, 'r', encoding='utf-8', errors='replace') as f:
            return [line.rstrip('\r\n') for line in deque(f, maxlen=limit)]
    except OSError:
        return []


def safe_basename(raw_name: str) -> str:
    """Return a path-traversal-safe basename or empty string if invalid."""
    if not isinstance(raw_name, str):
        return ''
    name = os.path.basename(raw_name)
    if not name or name in ('.', '..'):
        return ''
    return name


def _encode_snapshot_jpeg(bgr_or_jpg) -> Optional[bytes]:
    """Normalize raw JPEG bytes or OpenCV BGR ndarray into JPEG bytes."""
    if bgr_or_jpg is None:
        return None
    if isinstance(bgr_or_jpg, (bytes, bytearray)):
        raw = bytes(bgr_or_jpg)
        return raw if len(raw) > 0 else None
    if isinstance(bgr_or_jpg, np.ndarray) and bgr_or_jpg.size > 0:
        if hasattr(cv2, 'imencode'):
            ok, jpg = cv2.imencode('.jpg', bgr_or_jpg, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
            if ok:
                return jpg.tobytes()
        try:
            rgb = bgr_or_jpg[:, :, ::-1] if bgr_or_jpg.ndim == 3 and bgr_or_jpg.shape[2] >= 3 else bgr_or_jpg
            buf = io.BytesIO()
            PILImage.fromarray(rgb.astype(np.uint8)).save(buf, format='JPEG', quality=82)
            return buf.getvalue()
        except Exception:
            return None
    return None


def _write_event_snap_meta_locked(snaps: List[Dict[str, Any]], meta_file: str) -> None:
    parent = os.path.dirname(meta_file)
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp_path = f'{meta_file}.tmp.{os.getpid()}.{threading.get_ident()}'
    try:
        with open(tmp_path, 'w', encoding='utf-8') as f:
            json.dump(snaps, f, ensure_ascii=False, indent=2)
        os.replace(tmp_path, meta_file)
    except Exception:
        try:
            if os.path.exists(tmp_path):
                os.remove(tmp_path)
        except Exception:
            pass
        with open(meta_file, 'w', encoding='utf-8') as f:
            json.dump(snaps, f, ensure_ascii=False, indent=2)


def load_event_snapshots(meta_file: Optional[str] = None) -> List[Dict[str, Any]]:
    """Thread-safe read of persisted event snapshot metadata list (newest first)."""
    path = meta_file or EVENT_SNAP_META
    with _EVENT_SNAP_LOCK:
        if not os.path.isfile(path):
            return []
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            return list(data) if isinstance(data, list) else []
        except Exception:
            return []


def save_event_snapshot(evt: dict, bgr_or_jpg, snap_dir: Optional[str] = None, meta_file: Optional[str] = None, max_items: int = EVENT_SNAP_MAX) -> Optional[Dict[str, Any]]:
    """Thread-safe persistence of familiar/stranger event snapshot with ring-buffer cleanup."""
    global _EVENT_SNAP_SEQ
    if not isinstance(evt, dict):
        return None
    jpg_bytes = _encode_snapshot_jpeg(bgr_or_jpg)
    if not jpg_bytes:
        return None

    target_dir = snap_dir or EVENT_SNAP_DIR
    target_meta = meta_file or (os.path.join(target_dir, 'snapshots.json') if snap_dir else EVENT_SNAP_META)
    limit = max(1, int(max_items))

    with _EVENT_SNAP_LOCK:
        os.makedirs(target_dir, exist_ok=True)
        _EVENT_SNAP_SEQ += 1
        ts_ms = int(time.time() * 1000)
        evt_type = re.sub(r'[^a-zA-Z0-9_-]+', '_', str(evt.get('type') or 'event')).strip('_') or 'event'
        snap_id = f'{ts_ms}_{_EVENT_SNAP_SEQ}'
        fname = f'snap_{snap_id}_{evt_type}.jpg'
        fpath = os.path.join(target_dir, fname)
        with open(fpath, 'wb') as f:
            f.write(jpg_bytes)

        snaps: List[Dict[str, Any]] = []
        if os.path.isfile(target_meta):
            try:
                with open(target_meta, 'r', encoding='utf-8') as f:
                    loaded = json.load(f)
                if isinstance(loaded, list):
                    snaps = loaded
            except Exception:
                snaps = []

        rec: Dict[str, Any] = {
            'id': snap_id,
            'type': str(evt.get('type') or ''),
            'level': str(evt.get('level') or 'info'),
            'name': str(evt.get('name') or ''),
            'similarity': evt.get('similarity'),
            'message': str(evt.get('message') or ''),
            'time': str(evt.get('time') or time.strftime('%H:%M:%S')),
            'file': fname,
            'image_url': f'/api/v1/events/snapshots/{fname}',
        }
        snaps.insert(0, rec)
        overflow = snaps[limit:]
        snaps = snaps[:limit]
        for old in overflow:
            old_file = safe_basename(str(old.get('file') or '')) if isinstance(old, dict) else ''
            if old_file:
                old_path = os.path.join(target_dir, old_file)
                try:
                    if os.path.isfile(old_path):
                        os.remove(old_path)
                except OSError:
                    pass
        _write_event_snap_meta_locked(snaps, target_meta)
        return rec


def clear_event_snapshots(snap_dir: Optional[str] = None, meta_file: Optional[str] = None) -> List[Dict[str, Any]]:
    """Thread-safe removal of all stored event snapshots and metadata."""
    target_dir = snap_dir or EVENT_SNAP_DIR
    target_meta = meta_file or (os.path.join(target_dir, 'snapshots.json') if snap_dir else EVENT_SNAP_META)
    with _EVENT_SNAP_LOCK:
        os.makedirs(target_dir, exist_ok=True)
        for pattern in ('*.jpg', '*.jpeg', '*.png'):
            for fpath in glob.glob(os.path.join(target_dir, pattern)):
                try:
                    if os.path.isfile(fpath):
                        os.remove(fpath)
                except OSError:
                    pass
        _write_event_snap_meta_locked([], target_meta)
    return []


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def yaw_from_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def extract_face_descriptor(bgr_face: np.ndarray) -> np.ndarray:
    face = cv2.resize(bgr_face, (128, 128), interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(face, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
    eq = clahe.apply(gray)

    patch = cv2.resize(eq, (16, 16), interpolation=cv2.INTER_AREA).astype(np.float32).flatten()
    patch -= patch.mean()
    patch /= (np.linalg.norm(patch) + 1e-6)

    gx = cv2.Sobel(eq, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(eq, cv2.CV_32F, 0, 1, ksize=3)
    mag, ang = cv2.cartToPolar(gx, gy, angleInDegrees=True)
    hog_feats = []
    for r in range(4):
        for c in range(4):
            cm = mag[r * 32:(r + 1) * 32, c * 32:(c + 1) * 32]
            ca = ang[r * 32:(r + 1) * 32, c * 32:(c + 1) * 32] % 180.0
            hist, _ = np.histogram(ca, bins=8, range=(0.0, 180.0), weights=cm)
            hist = hist.astype(np.float32)
            hist /= (np.linalg.norm(hist) + 1e-6)
            hog_feats.append(hist)
    hog_vec = np.concatenate(hog_feats)
    hog_vec /= (np.linalg.norm(hog_vec) + 1e-6)

    ycrcb = cv2.cvtColor(face, cv2.COLOR_BGR2YCrCb)
    hsv = cv2.cvtColor(face, cv2.COLOR_BGR2HSV)
    col_vec = np.concatenate([
        cv2.calcHist([ycrcb], [1], None, [16], [0, 256]).flatten(),
        cv2.calcHist([ycrcb], [2], None, [16], [0, 256]).flatten(),
        cv2.calcHist([hsv], [0], None, [16], [0, 180]).flatten(),
        cv2.calcHist([hsv], [1], None, [16], [0, 256]).flatten(),
    ]).astype(np.float32)
    col_vec /= (np.linalg.norm(col_vec) + 1e-6)

    desc = np.concatenate([0.35 * patch, 0.45 * hog_vec, 0.20 * col_vec])
    desc /= (np.linalg.norm(desc) + 1e-6)
    return desc


FACE_ALGO_META = {
    'yunet_arcface': ('InsightFace ArcFace (MobileFaceNet 512-D ONNX · 超高精度)', 0.40, 'ArcFace-512D'),
    'yunet_sface': ('OpenCV SFace ONNX (128-D 余弦相似度)', 0.45, 'SFace-Cos'),
    'yunet_sface_l2': ('OpenCV SFace ONNX (128-D 欧氏距离 L2 严格模式)', 0.48, 'SFace-L2'),
    'haar_hog': ('Haar + CLAHE/HOG/色彩融合（零模型极速传统算法）', 0.70, 'Haar+HOG'),
}


class FaceEngine:
    """Thread-safe local face detector & familiar-person gallery supporting 4 live-switchable algorithms:
      1. yunet_arcface  : YuNet 5-pt align + InsightFace MobileFaceNet ArcFace (512-D ONNX)
      2. yunet_sface    : YuNet 5-pt align + OpenCV SFace (128-D ONNX Cosine)
      3. yunet_sface_l2 : YuNet 5-pt align + OpenCV SFace (128-D ONNX Normalized L2)
      4. haar_hog       : Zero-model Haar + CLAHE/HOG/YCrCb-HSV fallback
    """
    def __init__(self, faces_dir: str, meta_file: str):
        self.faces_dir = faces_dir
        self.meta_file = meta_file
        self.lock = threading.Lock()
        self.gallery = []
        self.greet_enabled = True
        self.tts_enabled = True
        self.last_greet_ts = {}
        self.active_banner = ''
        self.banner_until = 0.0

        self.backend = 'haar_hog'
        self.backend_label = FACE_ALGO_META['haar_hog'][0]
        self.threshold = FACE_ALGO_META['haar_hog'][1]
        self.yunet = None
        self.sface = None
        self.arcface_net = None
        self.detector = None

        # 1. Load ONNX deep face models if available
        model_dirs = [
            os.path.join(WS_DIR, 'models'),
            os.path.join(os.path.dirname(os.path.dirname(BASE_DIR)), 'models'),
            os.path.join(BASE_DIR, 'models'),
        ]
        if hasattr(cv2, 'FaceDetectorYN') and hasattr(cv2, 'FaceRecognizerSF'):
            for mdir in model_dirs:
                yn_path = os.path.join(mdir, 'face_detection_yunet_2023mar.onnx')
                sf_path = os.path.join(mdir, 'face_recognition_sface_2021dec.onnx')
                af_path = os.path.join(mdir, 'mobilefacenet_arcface.onnx')
                if os.path.isfile(yn_path) and os.path.isfile(sf_path):
                    try:
                        self.yunet = cv2.FaceDetectorYN.create(yn_path, '', (320, 320), 0.72, 0.3, 5000)
                        self.sface = cv2.FaceRecognizerSF.create(sf_path, '')
                    except Exception:
                        self.yunet = None
                        self.sface = None
                if os.path.isfile(af_path) and hasattr(cv2, 'dnn') and hasattr(cv2.dnn, 'readNetFromONNX'):
                    try:
                        self.arcface_net = cv2.dnn.readNetFromONNX(af_path)
                    except Exception:
                        self.arcface_net = None
                if self.yunet is not None:
                    break

        # Choose strongest available default backend
        if self.yunet is not None and self.sface is not None and self.arcface_net is not None:
            self.backend = 'yunet_arcface'
        elif self.yunet is not None and self.sface is not None:
            self.backend = 'yunet_sface'
        else:
            self.backend = 'haar_hog'
        self.backend_label = FACE_ALGO_META[self.backend][0]
        self.threshold = FACE_ALGO_META[self.backend][1]

        # 2. Fallback Haar Cascade detector (supports both apt opencv4 and pip opencv-python)
        if hasattr(cv2, 'CascadeClassifier'):
            cv2_haar_dir = getattr(getattr(cv2, 'data', None), 'haarcascades', '') or ''
            haar_candidates = [
                os.path.join(cv2_haar_dir, 'haarcascade_frontalface_default.xml') if cv2_haar_dir else '',
                '/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml',
                '/usr/share/opencv4/haarcascades/haarcascade_frontalface_alt2.xml',
            ]
            for path in haar_candidates:
                if path and os.path.exists(path):
                    d = cv2.CascadeClassifier(path)
                    if not d.empty():
                        self.detector = d
                        break

        self._ensure_default_face()
        self.reload()

    def available_algorithms(self) -> List[Dict[str, Any]]:
        has_sf = self.yunet is not None and self.sface is not None
        has_af = has_sf and self.arcface_net is not None
        avail = {
            'yunet_arcface': has_af,
            'yunet_sface': has_sf,
            'yunet_sface_l2': has_sf,
            'haar_hog': True,
        }
        return [
            {
                'id': aid,
                'name': meta[0],
                'default_threshold': meta[1],
                'available': avail[aid],
            }
            for aid, meta in FACE_ALGO_META.items()
        ]

    def set_algorithm(self, algo_id: str) -> Tuple[bool, str]:
        if algo_id not in FACE_ALGO_META:
            return False, f'不支持的人脸算法: {algo_id}'
        avail_map = {a['id']: a['available'] for a in self.available_algorithms()}
        if not avail_map.get(algo_id, False):
            return False, f'算法 {algo_id} 所需 ONNX 模型未就绪，请检查 models/ 目录'
        with self.lock:
            self.backend = algo_id
            self.backend_label = FACE_ALGO_META[algo_id][0]
            self.threshold = FACE_ALGO_META[algo_id][1]
        self.reload()
        return True, f'已切换人脸比对算法为：{self.backend_label}（推荐阈值 {int(self.threshold * 100)}%）'

    def _ensure_default_face(self):
        # Seed default familiar face "老王" if gallery is empty and package asset exists
        pkg_face = os.path.join(WS_DIR, 'install/courtyard_patrol_bot/share/courtyard_patrol_bot/known_faces/laowang.png')
        dst = os.path.join(self.faces_dir, 'laowang.png')
        if not os.path.exists(dst) and os.path.exists(pkg_face):
            with open(pkg_face, 'rb') as fsrc, open(dst, 'wb') as fdst:
                fdst.write(fsrc.read())
        if not os.path.exists(self.meta_file):
            meta = {}
            if os.path.exists(dst):
                meta['laowang'] = {
                    'key': 'laowang',
                    'name': '老王',
                    'en_name': 'LaoWang',
                    'greeting': '你好，老王！欢迎回家！',
                    'file': 'laowang.png',
                    'created_at': time.strftime('%Y-%m-%d %H:%M:%S'),
                }
            with open(self.meta_file, 'w', encoding='utf-8') as f:
                json.dump(meta, f, ensure_ascii=False, indent=2)

    def _detect_yunet(self, bgr: np.ndarray):
        if self.yunet is None or bgr is None or bgr.size == 0:
            return []
        h, w = bgr.shape[:2]
        self.yunet.setInputSize((w, h))
        _, faces = self.yunet.detect(bgr)
        if faces is None or len(faces) == 0:
            return []
        return faces

    def detect_faces(self, bgr: np.ndarray):
        if bgr is None:
            return []
        if (self.backend.startswith('yunet_') or self.detector is None) and self.yunet is not None:
            raw_faces = self._detect_yunet(bgr)
            return [(int(f[0]), int(f[1]), int(f[2]), int(f[3])) for f in raw_faces]
        if self.detector is None:
            return []
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.equalizeHist(gray)
        faces = self.detector.detectMultiScale(gray, scaleFactor=1.12, minNeighbors=4, minSize=(36, 36))
        return faces if len(faces) > 0 else []

    def _extract_embedding(self, bgr: np.ndarray, yunet_row=None):
        if self.backend == 'yunet_arcface' and self.arcface_net is not None and self.sface is not None:
            if yunet_row is not None:
                aligned = self.sface.alignCrop(bgr, yunet_row)
            else:
                aligned = cv2.resize(bgr, (112, 112), interpolation=cv2.INTER_AREA)
            blob = cv2.dnn.blobFromImage(aligned, 1.0 / 127.5, (112, 112), (127.5, 127.5, 127.5), swapRB=True)
            self.arcface_net.setInput(blob)
            emb = self.arcface_net.forward().flatten().astype(np.float32)
            emb /= (np.linalg.norm(emb) + 1e-6)
            return emb
        if self.backend in ('yunet_sface', 'yunet_sface_l2') and self.sface is not None:
            if yunet_row is not None:
                aligned = self.sface.alignCrop(bgr, yunet_row)
            else:
                aligned = cv2.resize(bgr, (112, 112), interpolation=cv2.INTER_AREA)
            return self.sface.feature(aligned)
        return extract_face_descriptor(bgr)

    def _match_embedding(self, emb1, emb2) -> float:
        if self.backend == 'yunet_arcface':
            return float(np.dot(emb1, emb2))
        if self.backend == 'yunet_sface_l2' and self.sface is not None:
            dist = float(self.sface.match(emb1, emb2, cv2.FaceRecognizerSF_FR_NORM_L2))
            return max(0.0, min(1.0, 1.0 - dist / 2.0))
        if self.backend == 'yunet_sface' and self.sface is not None:
            return float(self.sface.match(emb1, emb2, cv2.FaceRecognizerSF_FR_COSINE))
        return float(np.dot(emb1, emb2))

    def reload(self):
        with self.lock:
            meta = {}
            if os.path.exists(self.meta_file):
                try:
                    with open(self.meta_file, 'r', encoding='utf-8') as f:
                        meta = json.load(f)
                except Exception:
                    meta = {}

            new_gallery = []
            for key, info in meta.items():
                fpath = os.path.join(self.faces_dir, info.get('file', f'{key}.png'))
                if not os.path.exists(fpath):
                    continue
                img = cv2.imread(fpath)
                if img is None:
                    continue
                if self.backend.startswith('yunet_') and self.yunet is not None:
                    raw_faces = self._detect_yunet(img)
                    if len(raw_faces) > 0:
                        best_row = max(raw_faces, key=lambda r: float(r[2]) * float(r[3]))
                        desc = self._extract_embedding(img, best_row)
                    else:
                        desc = self._extract_embedding(img, None)
                else:
                    faces = self.detect_faces(img)
                    if len(faces) > 0:
                        x, y, w, h = max(faces, key=lambda b: b[2] * b[3])
                        roi = img[y:y + h, x:x + w]
                    else:
                        H, W = img.shape[:2]
                        roi = img[int(H * 0.12):int(H * 0.88), int(W * 0.12):int(W * 0.88)]
                    desc = extract_face_descriptor(roi)
                item = dict(info)
                item['key'] = key
                item['desc'] = desc
                new_gallery.append(item)
            self.gallery = new_gallery

    def list_faces(self):
        with self.lock:
            return [
                {
                    'key': p['key'],
                    'name': p.get('name', p['key']),
                    'en_name': p.get('en_name', p['key']),
                    'greeting': p.get('greeting', ''),
                    'file': p.get('file', ''),
                    'created_at': p.get('created_at', ''),
                    'image_url': f"/api/v1/faces/image/{urllib.parse.quote(p.get('file', ''))}",
                }
                for p in self.gallery
            ]

    def enroll(self, name: str, greeting: str, bgr_img: np.ndarray):
        faces = self.detect_faces(bgr_img)
        face_detected = len(faces) > 0
        if face_detected:
            x, y, w, h = max(faces, key=lambda b: b[2] * b[3])
            pad = int(0.22 * max(w, h))
            x0 = max(0, x - pad)
            y0 = max(0, y - pad)
            x1 = min(bgr_img.shape[1], x + w + pad)
            y1 = min(bgr_img.shape[0], y + h + pad)
            crop = bgr_img[y0:y1, x0:x1]
        else:
            crop = bgr_img

        crop = cv2.resize(crop, (384, 384), interpolation=cv2.INTER_AREA)
        safe_key = re.sub(r'[^a-zA-Z0-9_]+', '', name.encode('ascii', 'ignore').decode('ascii')).lower()
        if not safe_key:
            safe_key = f'person_{int(time.time())}'
        else:
            safe_key = f'{safe_key}_{int(time.time()) % 10000}'
        fname = f'{safe_key}.png'
        fpath = os.path.join(self.faces_dir, fname)
        cv2.imwrite(fpath, crop)

        with self.lock:
            meta = {}
            if os.path.exists(self.meta_file):
                with open(self.meta_file, 'r', encoding='utf-8') as f:
                    meta = json.load(f)
            meta[safe_key] = {
                'key': safe_key,
                'name': name,
                'en_name': re.sub(r'[^a-zA-Z0-9_-]', '', name) or safe_key,
                'greeting': greeting or f'你好，{name}！欢迎回家！',
                'file': fname,
                'created_at': time.strftime('%Y-%m-%d %H:%M:%S'),
            }
            with open(self.meta_file, 'w', encoding='utf-8') as f:
                json.dump(meta, f, ensure_ascii=False, indent=2)

        self.reload()
        return {'key': safe_key, 'name': name, 'face_detected': face_detected, 'file': fname}

    def delete(self, key: str) -> bool:
        with self.lock:
            if not os.path.exists(self.meta_file):
                return False
            with open(self.meta_file, 'r', encoding='utf-8') as f:
                meta = json.load(f)
            if key not in meta:
                return False
            fname = safe_basename(meta[key].get('file', ''))
            del meta[key]
            with open(self.meta_file, 'w', encoding='utf-8') as f:
                json.dump(meta, f, ensure_ascii=False, indent=2)
            if fname:
                fpath = os.path.join(self.faces_dir, fname)
                if os.path.exists(fpath):
                    os.remove(fpath)
        self.reload()
        return True

    def process_frame(self, frame: np.ndarray, event_cb=None):
        ann = frame.copy()
        now = time.time()
        with self.lock:
            gallery = list(self.gallery)
            thresh = self.threshold
            greet_on = self.greet_enabled
            tts_on = self.tts_enabled

        cv2.rectangle(ann, (0, 0), (ann.shape[1], 30), (16, 22, 32), -1)
        eng_tag = FACE_ALGO_META.get(self.backend, ('', 0.5, 'Haar+HOG'))[2]
        cv2.putText(
            ann,
            f'YARDBOT [{eng_tag}] | Gallery: {len(gallery)} | Greet: {"ON" if greet_on else "OFF"} | Thresh: {thresh:.2f}',
            (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (130, 200, 255), 1, cv2.LINE_AA
        )

        if self.backend.startswith('yunet_') and self.yunet is not None:
            raw_faces = self._detect_yunet(frame)
            detections = [((max(0, int(r[0])), max(0, int(r[1])), int(r[2]), int(r[3])), r) for r in raw_faces]
        else:
            detections = [(box, None) for box in self.detect_faces(frame)]

        for (x, y, w, h), yunet_row in detections:
            if w <= 0 or h <= 0:
                continue
            if yunet_row is not None:
                desc = self._extract_embedding(frame, yunet_row)
            else:
                roi = frame[y:y + h, x:x + w]
                desc = extract_face_descriptor(roi)
            best_score = -1.0
            best_person = None
            for p in gallery:
                sc = self._match_embedding(desc, p['desc'])
                if sc > best_score:
                    best_score = sc
                    best_person = p

            if best_person is not None and best_score >= thresh:
                color = (45, 220, 90)
                lbl = f"{best_person.get('en_name', best_person['key'])} [FAMILIAR] {best_score*100:.1f}%"
                cv2.rectangle(ann, (x, y), (x + w, y + h), color, 3)
                cv2.rectangle(ann, (x, max(32, y - 24)), (x + max(w, 240), y), color, -1)
                cv2.putText(ann, lbl, (x + 4, max(48, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (10, 20, 10), 2, cv2.LINE_AA)

                if greet_on:
                    self.active_banner = f"GREETING: Hello {best_person.get('en_name', best_person['key'])}! Welcome Home!"
                    self.banner_until = now + 5.0
                    last_t = self.last_greet_ts.get(best_person['key'], 0.0)
                    if now - last_t > 10.0:
                        self.last_greet_ts[best_person['key']] = now
                        if tts_on:
                            speak_text_async(best_person.get('greeting') or f"你好，{best_person['name']}！欢迎回家！")
                        if event_cb:
                            event_cb({
                                'type': 'familiar_greeting',
                                'level': 'success',
                                'name': best_person['name'],
                                'similarity': round(best_score, 3),
                                'message': f"识别到熟人【{best_person['name']}】(相似度 {best_score*100:.1f}%) -> 主动打招呼：{best_person['greeting']}",
                                'time': time.strftime('%H:%M:%S'),
                            })
            else:
                color = (30, 145, 255)
                lbl = f"STRANGER {max(0.0, best_score)*100:.1f}%"
                cv2.rectangle(ann, (x, y), (x + w, y + h), color, 3)
                cv2.rectangle(ann, (x, max(32, y - 24)), (x + max(w, 180), y), color, -1)
                cv2.putText(ann, lbl, (x + 4, max(48, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (15, 15, 15), 2, cv2.LINE_AA)
                last_t = self.last_greet_ts.get('_stranger', 0.0)
                if now - last_t > 10.0:
                    self.last_greet_ts['_stranger'] = now
                    stranger_evt = {
                        'type': 'stranger_detected',
                        'level': 'warn',
                        'similarity': round(max(0.0, best_score), 3),
                        'message': f"检测到陌生访客 (最高相似度 {max(0.0, best_score)*100:.1f}% < {thresh*100:.0f}%) -> 保持警戒，不触发熟人问候",
                        'time': time.strftime('%H:%M:%S'),
                    }
                    send_stranger_webhook_async(stranger_evt)
                    if event_cb:
                        event_cb(stranger_evt)

        if now < self.banner_until and self.active_banner:
            cv2.rectangle(ann, (0, ann.shape[0] - 42), (ann.shape[1], ann.shape[0]), (25, 130, 55), -1)
            cv2.putText(ann, self.active_banner, (14, ann.shape[0] - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA)

        return ann


class YardBotBridge(Node):
    """ROS 2 Bridge Node powering sensor telemetry, live map/scan/camera feeds, teleop, and Nav2 patrol."""
    def __init__(self, face_engine: FaceEngine):
        super().__init__('yardbot_web_bridge')
        self.face_engine = face_engine
        self.bridge = CvBridge()
        self.lock = threading.Lock()

        # Sensor freshness trackers (timestamps deque for Hz calculation)
        self.ts_scan = deque(maxlen=30)
        self.ts_odom = deque(maxlen=30)
        self.ts_cam = deque(maxlen=20)
        self.ts_imu = deque(maxlen=30)
        self.scan_beams = 0
        self.cam_res = ''

        # Robot & Map state
        self.robot_pose = {'x': 0.0, 'y': -3.4, 'yaw': 0.0}
        self.cats = {}
        self.scan_points = []      # list of [x, y] in map/world frame (downsampled)
        self.global_plan = []      # list of [x, y] from /plan
        self.trail = deque(maxlen=400)
        self.live_map_png = None
        self.live_map_meta = None
        self.map_stats = {'updates': 0, 'width': 0, 'height': 0, 'explored_m2': 0.0, 'occupied_cells': 0}
        self.latest_raw_bgr = None
        self.latest_ann_jpg = None
        self.events = deque(maxlen=80)

        # Patrol & Nav2 Algorithm state
        self.patrol_running = False
        self.patrol_cancel = False
        self.patrol_status = '空闲'
        self.current_wp_idx = -1
        self.planner_id = 'GridBased'
        self.controller_id = 'FollowPath'

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.greet_pub = self.create_publisher(String, '/greeting_event', 10)

        # Nav2 Action Clients
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.follow_client = ActionClient(self, FollowPath, 'follow_path')

        # Subscriptions
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, sensor_qos)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
        self.create_subscription(Path, '/plan', self.plan_cb, 10)
        self.create_subscription(Image, '/front_camera/image_raw', self.cam_cb, sensor_qos)
        self.create_subscription(Image, '/camera/image_raw', self.cam_cb, sensor_qos)
        self.create_subscription(Imu, '/imu', self.imu_cb, sensor_qos)
        for cname, clabel in (('cat_orange', '橘猫'), ('cat_calico', '三花猫'), ('cat_black', '小黑猫')):
            self.create_subscription(Odometry, f'/{cname}/odom', lambda m, n=cname, l=clabel: self.cat_cb(n, l, m), 10)

        self.add_event({'type': 'system', 'level': 'info', 'message': 'YardBot Web ROS 2 桥接节点已启动', 'time': time.strftime('%H:%M:%S')})

    def add_event(self, evt: dict):
        with self.lock:
            snap_src = self.latest_ann_jpg if self.latest_ann_jpg is not None else self.latest_raw_bgr
        if evt.get('type') in ('familiar_greeting', 'stranger_detected'):
            if snap_src is not None:
                try:
                    snap = save_event_snapshot(evt, snap_src)
                    if snap and 'image_url' not in evt:
                        evt = dict(evt)
                        evt['image_url'] = snap['image_url']
                except Exception:
                    pass
            m = String()
            m.data = json.dumps(evt, ensure_ascii=False)
            self.greet_pub.publish(m)
        with self.lock:
            self.events.appendleft(evt)

    def _hz(self, dq):
        now = time.time()
        recent = [t for t in dq if now - t < 3.0]
        if len(recent) < 2:
            return 0.0
        dt = recent[-1] - recent[0]
        return round((len(recent) - 1) / max(dt, 0.05), 1)

    def map_cb(self, msg: OccupancyGrid):
        w, h = msg.info.width, msg.info.height
        if w == 0 or h == 0:
            return
        arr = np.array(msg.data, dtype=np.int16).reshape((h, w))
        # Flip vertically so row 0 is North (top) matching PGM convention
        arr = np.flipud(arr)
        free_cnt = int(np.count_nonzero(arr == 0))
        occ_cnt = int(np.count_nonzero(arr >= 50))
        res = float(msg.info.resolution)
        explored_m2 = round((free_cnt + occ_cnt) * res * res, 1)

        # RViz2-style high-contrast map palette (dark slate unknown, crisp white free, deep charcoal walls)
        rgb = np.full((h, w, 3), (38, 46, 58), dtype=np.uint8)
        rgb[arr == 0] = (232, 238, 244)
        rgb[arr >= 50] = (14, 18, 26)
        buf = io.BytesIO()
        PILImage.fromarray(rgb).save(buf, format='PNG')
        with self.lock:
            self.live_map_png = buf.getvalue()
            self.live_map_meta = {
                'width': w,
                'height': h,
                'resolution': res,
                'origin': [float(msg.info.origin.position.x), float(msg.info.origin.position.y), 0.0],
            }
            self.map_stats = {
                'updates': self.map_stats.get('updates', 0) + 1,
                'width': w,
                'height': h,
                'explored_m2': explored_m2,
                'occupied_cells': occ_cnt,
            }

    def scan_cb(self, msg: LaserScan):
        now = time.time()
        self.ts_scan.append(now)
        self.scan_beams = len(msg.ranges)
        with self.lock:
            rx, ry, ryaw = self.robot_pose['x'], self.robot_pose['y'], self.robot_pose['yaw']
        pts = []
        step = max(1, len(msg.ranges) // 90)
        for i in range(0, len(msg.ranges), step):
            r = msg.ranges[i]
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                a = ryaw + msg.angle_min + i * msg.angle_increment
                pts.append([round(rx + r * math.cos(a), 2), round(ry + r * math.sin(a), 2)])
        with self.lock:
            self.scan_points = pts

    def odom_cb(self, msg: Odometry):
        self.ts_odom.append(time.time())
        p = msg.pose.pose.position
        yaw = yaw_from_q(msg.pose.pose.orientation)
        with self.lock:
            self.robot_pose = {'x': round(p.x, 3), 'y': round(p.y, 3), 'yaw': round(yaw, 3)}
            if not self.trail or math.hypot(p.x - self.trail[-1][0], p.y - self.trail[-1][1]) > 0.18:
                self.trail.append([round(p.x, 2), round(p.y, 2)])

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        yaw = yaw_from_q(msg.pose.pose.orientation)
        with self.lock:
            self.robot_pose = {'x': round(p.x, 3), 'y': round(p.y, 3), 'yaw': round(yaw, 3)}

    def plan_cb(self, msg: Path):
        pts = [[round(ps.pose.position.x, 2), round(ps.pose.position.y, 2)] for ps in msg.poses[::max(1, len(msg.poses) // 80)]]
        with self.lock:
            self.global_plan = pts

    def imu_cb(self, msg: Imu):
        self.ts_imu.append(time.time())

    def cat_cb(self, name: str, label: str, msg: Odometry):
        p = msg.pose.pose.position
        with self.lock:
            self.cats[name] = {'name': name, 'label': label, 'x': round(p.x, 2), 'y': round(p.y, 2)}

    def cam_cb(self, msg: Image):
        self.ts_cam.append(time.time())
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        self.cam_res = f'{bgr.shape[1]}x{bgr.shape[0]}'
        pending_evts = []
        ann = self.face_engine.process_frame(bgr, event_cb=pending_evts.append)
        ok, jpg = cv2.imencode('.jpg', ann, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
        jpg_bytes = jpg.tobytes() if ok else None
        with self.lock:
            self.latest_raw_bgr = bgr
            if jpg_bytes is not None:
                self.latest_ann_jpg = jpg_bytes
        for evt in pending_evts:
            self.add_event(evt)

    def send_teleop(self, vx: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def publish_initial_pose(self, x: float, y: float, yaw: float = 0.0):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        _, _, qz, qw = quat_from_yaw(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.15
        msg.pose.covariance[7] = 0.15
        msg.pose.covariance[35] = 0.08
        self.init_pose_pub.publish(msg)

    def probe_sensors(self, mode: str):
        scan_hz = self._hz(self.ts_scan)
        odom_hz = self._hz(self.ts_odom)
        cam_hz = self._hz(self.ts_cam)
        imu_hz = self._hz(self.ts_imu)

        # Physical hardware device checks
        lidar_devs = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*') + glob.glob('/dev/rplidar*') + glob.glob('/dev/ydlidar*'))
        cam_devs = sorted(glob.glob('/dev/video*'))
        serial_devs = sorted(glob.glob('/dev/ttyTHS*'))
        has_can = os.path.exists('/sys/class/net/can0')
        nav2_ready = self.plan_client.server_is_ready() and self.follow_client.server_is_ready()

        if mode == 'sim':
            sensors = [
                {
                    'id': 'lidar', 'name': '2D 激光雷达 (/scan)',
                    'ok': scan_hz > 0,
                    'detail': f'仿真在线 · {scan_hz} Hz · {self.scan_beams} 线' if scan_hz > 0 else '未检测到 /scan（请先启动建图或导航仿真）',
                },
                {
                    'id': 'camera', 'name': '前置 RGB 相机',
                    'ok': cam_hz > 0,
                    'detail': f'仿真在线 · {cam_hz} Hz · {self.cam_res}' if cam_hz > 0 else '未检测到相机流（导航模式下自动拉起）',
                },
                {
                    'id': 'odom', 'name': '差速底盘里程计 (/odom)',
                    'ok': odom_hz > 0,
                    'detail': f'仿真在线 · {odom_hz} Hz' if odom_hz > 0 else '未检测到 /odom',
                },
                {
                    'id': 'nav2', 'name': 'Nav2 规划与避障引擎',
                    'ok': nav2_ready,
                    'detail': 'A* + DWB Action 服务就绪' if nav2_ready else '待机（进入导航页启动 Nav2）',
                },
            ]
        else:
            sensors = [
                {
                    'id': 'lidar', 'name': '物理激光雷达 (USB/串口)',
                    'ok': scan_hz > 0 or len(lidar_devs) > 0,
                    'detail': (f'话题在线 {scan_hz} Hz' if scan_hz > 0 else f'发现设备 {", ".join(lidar_devs[:2])}，待启动驱动') if (scan_hz > 0 or lidar_devs) else '未探测到 /dev/ttyUSB* 或 /scan 雷达数据',
                },
                {
                    'id': 'camera', 'name': '物理相机 (/dev/video*)',
                    'ok': cam_hz > 0 or len(cam_devs) > 0,
                    'detail': (f'图像流在线 {cam_hz} Hz ({self.cam_res})' if cam_hz > 0 else f'发现设备 {", ".join(cam_devs[:2])}') if (cam_hz > 0 or cam_devs) else '未探测到 /dev/video* 摄像头设备',
                },
                {
                    'id': 'odom', 'name': '物理底盘 (CAN / 串口 / /odom)',
                    'ok': odom_hz > 0 or has_can or len(serial_devs) > 0,
                    'detail': f'/odom 在线 {odom_hz} Hz' if odom_hz > 0 else (f'硬件接口: {"can0 " if has_can else ""}{",".join(serial_devs[:2])}（待接底盘驱动）' if (has_can or serial_devs) else '未探测到底盘 /odom 或 CAN 设备'),
                },
                {
                    'id': 'imu', 'name': 'IMU 惯导 (/imu)',
                    'ok': imu_hz > 0,
                    'detail': f'在线 {imu_hz} Hz' if imu_hz > 0 else '可选传感器未接入（仅使用轮速里程计）',
                },
            ]
        return sensors

    def start_patrol_thread(self, waypoints: list, loop_patrol: bool = False):
        if self.patrol_running:
            return False, '巡逻任务正在运行中'
        if not waypoints:
            return False, '请先在地图上划定至少 1 个巡逻航点'
        self.patrol_cancel = False
        self.patrol_running = True
        t = threading.Thread(target=self._patrol_worker, args=(waypoints, loop_patrol), daemon=True)
        t.start()
        return True, f'已启动 Nav2 路线巡逻（共 {len(waypoints)} 个航点）'

    def stop_patrol(self):
        self.patrol_cancel = True
        self.patrol_status = '已紧急停止'
        self.send_teleop(0.0, 0.0)
        self.add_event({'type': 'patrol', 'level': 'warn', 'message': '已触发急停，停止当前巡逻并归零速度', 'time': time.strftime('%H:%M:%S')})

    def _patrol_worker(self, waypoints, loop_patrol):
        try:
            self.patrol_status = '等待 Nav2 与传感器 (/scan, /odom) 就绪...'
            t_wait = time.time() + 35.0
            while not self.patrol_cancel and time.time() < t_wait:
                if (
                    self.plan_client.server_is_ready()
                    and self.follow_client.server_is_ready()
                    and self._hz(self.ts_odom) > 0
                    and self._hz(self.ts_scan) > 0
                ):
                    break
                time.sleep(0.5)

            if not (self.plan_client.server_is_ready() and self.follow_client.server_is_ready()):
                self.patrol_status = 'Nav2 服务未就绪，请检查日志或重试'
                self.add_event({'type': 'patrol', 'level': 'error', 'message': self.patrol_status, 'time': time.strftime('%H:%M:%S')})
                return

            # Seed AMCL initial pose from current pose
            with self.lock:
                ix, iy, iyaw = self.robot_pose['x'], self.robot_pose['y'], self.robot_pose['yaw']
                self.trail.clear()
            for _ in range(2):
                self.publish_initial_pose(ix, iy, iyaw)
                time.sleep(0.6)

            self.add_event({'type': 'patrol', 'level': 'info', 'message': f'开始按划定路线巡逻（{len(waypoints)} 个航点，Nav2 A* + DWB 实时避障）', 'time': time.strftime('%H:%M:%S')})

            while not self.patrol_cancel:
                for idx, wp in enumerate(waypoints):
                    if self.patrol_cancel:
                        break
                    self.current_wp_idx = idx
                    tx = float(wp['x'])
                    ty = float(wp['y'])
                    tyaw = float(wp.get('yaw', 0.0))
                    pause_s = float(wp.get('pause', 1.5))
                    wname = wp.get('name', f'航点 {idx + 1}')
                    self.patrol_status = f'巡逻中 [{idx + 1}/{len(waypoints)}] → {wname} ({tx:.2f}, {ty:.2f})'
                    self.add_event({'type': 'patrol', 'level': 'info', 'message': f'Nav2 规划前往 {wname} ({tx:.2f}, {ty:.2f})', 'time': time.strftime('%H:%M:%S')})

                    self._nav_single_wp(tx, ty, tyaw, wname)

                    t_end = time.time() + pause_s
                    while not self.patrol_cancel and time.time() < t_end:
                        time.sleep(0.15)

                if not loop_patrol:
                    break

            if not self.patrol_cancel:
                self.patrol_status = '巡逻任务已完成'
                self.add_event({'type': 'patrol', 'level': 'success', 'message': '划定路线巡逻与避障任务全部完成！', 'time': time.strftime('%H:%M:%S')})
        finally:
            self.patrol_running = False
            self.current_wp_idx = -1
            self.send_teleop(0.0, 0.0)

    def _nav_single_wp(self, x: float, y: float, yaw: float, label: str):
        for attempt in range(1, 3):
            if self.patrol_cancel:
                return
            pgoal = ComputePathToPose.Goal()
            pgoal.planner_id = self.planner_id or 'GridBased'
            pgoal.pose.header.frame_id = 'map'
            pgoal.pose.header.stamp.sec = 0
            pgoal.pose.header.stamp.nanosec = 0
            pgoal.pose.pose.position.x = x
            pgoal.pose.pose.position.y = y
            _, _, qz, qw = quat_from_yaw(yaw)
            pgoal.pose.pose.orientation.z = qz
            pgoal.pose.pose.orientation.w = qw

            pfut = self.plan_client.send_goal_async(pgoal)
            t0 = time.time()
            while not pfut.done() and time.time() - t0 < 8.0 and not self.patrol_cancel:
                time.sleep(0.05)
            if not pfut.done() or not pfut.result() or not pfut.result().accepted:
                time.sleep(1.0)
                continue
            prfut = pfut.result().get_result_async()
            t0 = time.time()
            while not prfut.done() and time.time() - t0 < 10.0 and not self.patrol_cancel:
                time.sleep(0.05)
            if not prfut.done() or not prfut.result() or len(prfut.result().result.path.poses) == 0:
                time.sleep(1.0)
                continue

            path = prfut.result().result.path
            fgoal = FollowPath.Goal()
            fgoal.path = path
            fgoal.controller_id = self.controller_id or 'FollowPath'
            ffut = self.follow_client.send_goal_async(fgoal)
            t0 = time.time()
            while not ffut.done() and time.time() - t0 < 8.0 and not self.patrol_cancel:
                time.sleep(0.05)
            if not ffut.done() or not ffut.result() or not ffut.result().accepted:
                continue
            gh = ffut.result()
            frfut = gh.get_result_async()
            t0 = time.time()
            while not frfut.done() and time.time() - t0 < 40.0:
                if self.patrol_cancel:
                    gh.cancel_goal_async()
                    return
                time.sleep(0.1)
            if not frfut.done():
                gh.cancel_goal_async()
                continue
            with self.lock:
                dist = math.hypot(self.robot_pose['x'] - x, self.robot_pose['y'] - y)
            if frfut.result().status == 4 or dist < 0.48:
                self.add_event({'type': 'patrol', 'level': 'success', 'message': f'到达 {label} (误差 {dist:.2f}m)', 'time': time.strftime('%H:%M:%S')})
                return


class ProcessController:
    """Manages ROS 2 background stacks (Mapping / Nav2 Navigation / Virtual Display for Gazebo camera)."""
    def __init__(self, bridge: YardBotBridge):
        self.bridge = bridge
        self.lock = threading.Lock()
        self.mode = 'sim'             # 'sim' or 'real'
        self.active_stack = 'idle'    # 'idle' | 'mapping' | 'navigation'
        self.active_map = 'courtyard_map'
        self.procs = []
        self.hw_procs = {}            # 'camera' | 'lidar' | 'chassis' -> Popen
        self.xvfb_proc = None

    def _ensure_xvfb(self):
        if self.xvfb_proc is None or self.xvfb_proc.poll() is not None:
            self.xvfb_proc = subprocess.Popen(
                ['Xvfb', ':98', '-screen', '0', '960x540x24', '+extension', 'GLX', '+render', '-noreset'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            time.sleep(1.0)

    def _start_gazebo_capture(self):
        self._stop_gazebo_capture()
        env = os.environ.copy()
        env['DISPLAY'] = ':98'
        # Lightweight 2 FPS x11grab cropped directly to Gazebo 3D courtyard viewport (no sidebar / black borders)
        cmd = [
            'ffmpeg', '-y', '-loglevel', 'error',
            '-f', 'x11grab', '-video_size', '960x540', '-framerate', '2', '-i', ':98',
            '-vf', 'crop=350:300:270:73,scale=700:600:flags=lanczos',
            '-q:v', '5', '-f', 'image2', '-update', '1', '/tmp/yardbot_gazebo.jpg',
        ]
        try:
            self.gz_cap_proc = subprocess.Popen(cmd, env=env, preexec_fn=os.setsid, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            self.gz_cap_proc = None

    def _stop_gazebo_capture(self):
        p = getattr(self, 'gz_cap_proc', None)
        if p is not None:
            self._terminate_proc(p, wait_sec=0.4)
            self.gz_cap_proc = None
        try:
            if os.path.exists('/tmp/yardbot_gazebo.jpg'):
                os.remove('/tmp/yardbot_gazebo.jpg')
        except Exception:
            pass

    def _terminate_proc(self, p, wait_sec: float = 0.5):
        if p is None:
            return
        try:
            if p.poll() is None:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
                try:
                    p.wait(timeout=wait_sec)
                except subprocess.TimeoutExpired:
                    pass
            if p.poll() is None:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                try:
                    p.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    pass
        except Exception:
            pass

    def _stop_all_hw_locked(self):
        stopped = []
        for k in list(self.hw_procs.keys()):
            p = self.hw_procs.pop(k, None)
            if p is not None:
                self._terminate_proc(p, wait_sec=0.5)
                stopped.append(k)
        return stopped

    def stop_all_hw(self):
        with self.lock:
            stopped = self._stop_all_hw_locked()
        self.bridge.add_event({
            'type': 'hardware', 'level': 'info',
            'message': f'已停止全部硬件驱动（{", ".join(stopped) if stopped else "无运行中驱动"}）',
            'time': time.strftime('%H:%M:%S'),
        })
        return True, '已停止全部硬件驱动'

    def stop_all(self, include_hw: bool = True):
        with self.lock:
            self.bridge.stop_patrol()
            for p in self.procs:
                try:
                    if p.poll() is None:
                        os.killpg(os.getpgid(p.pid), signal.SIGINT)
                except Exception:
                    pass
            if self.procs:
                time.sleep(1.2)
            for p in self.procs:
                try:
                    if p.poll() is None:
                        os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                    p.wait(timeout=1.0)
                except Exception:
                    pass
            self.procs = []
            if include_hw:
                self._stop_all_hw_locked()
            self._stop_gazebo_capture()
            subprocess.run(
                ['bash', '-c', 'pkill -9 -f spawn_entity.py 2>/dev/null || true; killall -9 gzserver gzclient async_slam_toolbox_node map_server amcl planner_server controller_server recoveries_server bt_navigator lifecycle_manager robot_state_publisher yard_mapper_driver face_greeter cat_wanderer waypoint_follower 2>/dev/null || true'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            self.active_stack = 'idle'
            self.bridge.add_event({'type': 'system', 'level': 'info', 'message': '已停止当前 ROS 2 任务栈', 'time': time.strftime('%H:%M:%S')})

    def _spawn(self, cmd: str, use_xvfb: bool = False):
        env = os.environ.copy()
        env['PYTHONNOUSERSITE'] = '1'
        env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
        if use_xvfb:
            self._ensure_xvfb()
            env['DISPLAY'] = ':98'
            env['LIBGL_ALWAYS_SOFTWARE'] = '1'
        full_cmd = f'source /opt/ros/foxy/setup.bash && source {WS_DIR}/install/setup.bash && {cmd}'
        with open('/tmp/yardbot_stack.log', 'a') as log_f:
            p = subprocess.Popen(
                ['bash', '-c', full_cmd],
                env=env,
                preexec_fn=os.setsid,
                stdout=log_f,
                stderr=subprocess.STDOUT,
            )
        self.procs.append(p)
        return p

    def start_mapping(self, auto_drive: bool = True):
        self.stop_all(include_hw=(self.mode == 'sim'))
        with self.lock:
            with self.bridge.lock:
                self.bridge.trail.clear()
                self.bridge.cats.clear()
                self.bridge.scan_points = []
                self.bridge.global_plan = []
                self.bridge.live_map_png = None
                self.bridge.live_map_meta = None
                self.bridge.map_stats = {'updates': 0, 'width': 0, 'height': 0, 'explored_m2': 0.0, 'occupied_cells': 0}
            if self.mode == 'sim':
                drv = 'true' if auto_drive else 'false'
                self._spawn(f'ros2 launch courtyard_patrol_bot yard_mapping.launch.py gui:=true driver:={drv}', use_xvfb=True)
                self._start_gazebo_capture()
                msg = f'仿真建图已启动（Gazebo 3D + slam_toolbox，{"自动巡航扫描" if auto_drive else "手动遥控模式"}）'
            else:
                slam_cfg = os.path.join(WS_DIR, 'install/courtyard_patrol_bot/share/courtyard_patrol_bot/config/slam_params.yaml')
                self._spawn(f'ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file {slam_cfg} -p use_sim_time:=false', use_xvfb=False)
                msg = '物理世界建图已启动（slam_toolbox 等待真机 /scan 与 /odom 数据）'
            self.active_stack = 'mapping'
            self.bridge.add_event({'type': 'mapping', 'level': 'success', 'message': msg, 'time': time.strftime('%H:%M:%S')})
            return True, msg

    def save_map(self, name: str):
        safe = re.sub(r'[^a-zA-Z0-9_-]+', '_', name.strip()) or f'yard_map_{int(time.time())}'
        target = os.path.join(MAPS_DIR, safe)
        cmd = f'source /opt/ros/foxy/setup.bash && PYTHONNOUSERSITE=1 timeout 15 ros2 run nav2_map_server map_saver_cli -f {target} --ros-args -p save_map_timeout:=10000'
        res = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True)
        if os.path.exists(target + '.pgm') and os.path.exists(target + '.yaml'):
            self.active_map = safe
            self.bridge.add_event({'type': 'mapping', 'level': 'success', 'message': f'地图已保存：{safe}.pgm / .yaml', 'time': time.strftime('%H:%M:%S')})
            return True, f'地图 {safe} 保存成功', safe
        return False, f'保存失败（请确认 /map 话题有数据）：{(res.stderr or res.stdout)[-180:]}', safe

    def start_navigation(self, map_name: str):
        map_name = safe_basename(str(map_name or ''))
        if not map_name:
            return False, '非法地图名称'
        map_yaml = os.path.join(MAPS_DIR, f'{map_name}.yaml')
        if not os.path.exists(map_yaml):
            return False, f'地图文件不存在：{map_name}.yaml'
        self.stop_all(include_hw=(self.mode == 'sim'))
        with self.lock:
            self.active_map = map_name
            with self.bridge.lock:
                self.bridge.trail.clear()
                self.bridge.cats.clear()
                self.bridge.scan_points = []
                self.bridge.global_plan = []
            if self.mode == 'sim':
                # Note: face recognition runs natively inside YardBotBridge so we disable duplicate face_greeter
                self._spawn(
                    f'ros2 launch courtyard_patrol_bot yard_patrol.launch.py gui:=true rviz:=false patrol:=false map:={map_yaml}',
                    use_xvfb=True
                )
                self._start_gazebo_capture()
                msg = f'仿真导航系统已启动（Gazebo 3D 院子 + Nav2 + 相机人脸比对，地图：{map_name}）'
            else:
                nav_cfg = os.path.join(WS_DIR, 'install/courtyard_patrol_bot/share/courtyard_patrol_bot/config/nav2_params.yaml')
                self._spawn(
                    f'ros2 launch nav2_bringup bringup_launch.py map:={map_yaml} use_sim_time:=False params_file:={nav_cfg} autostart:=True',
                    use_xvfb=False
                )
                msg = f'物理世界 Nav2 导航已启动（地图：{map_name}，等待真机雷达/里程计/相机）'
            self.active_stack = 'navigation'
            self.bridge.add_event({'type': 'navigation', 'level': 'success', 'message': msg, 'time': time.strftime('%H:%M:%S')})
            return True, msg

    def hw_status(self):
        out = {}
        for k in HW_TARGETS:
            p = self.hw_procs.get(k)
            out[k] = (p is not None and p.poll() is None)
        return out

    def stop_hw(self, target: str):
        with self.lock:
            p = self.hw_procs.pop(target, None)
        if p is not None:
            self._terminate_proc(p, wait_sec=0.5)
        self.bridge.add_event({'type': 'hardware', 'level': 'info', 'message': f'已停止硬件驱动：{target}', 'time': time.strftime('%H:%M:%S')})
        return True, f'已停止 {target} 驱动'

    def start_hw(self, target: str, cfg: dict):
        if target not in HW_TARGETS:
            return False, f'未知硬件类型: {target}'
        self.stop_hw(target)
        env = os.environ.copy()
        env['PYTHONNOUSERSITE'] = '1'
        env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
        if target == 'camera':
            cam_type = str(cfg.get('camera_type', 'usb_v4l2')).strip() or 'usb_v4l2'
            dev = cfg.get('device', '/dev/video0')
            rtsp_url = str(cfg.get('rtsp_url', '')).strip()
            sensor_id = int(cfg.get('sensor_id', 0))
            flip_method = int(cfg.get('flip_method', 0))
            w = int(cfg.get('width', 640))
            h = int(cfg.get('height', 480))
            fps = int(cfg.get('fps', 15))
            script = os.path.join(HW_DIR, 'camera_driver.py')
            cmd = (
                f'python3 {script} --ros-args '
                f'-p camera_type:={cam_type} -p device:={dev} -p rtsp_url:="{rtsp_url}" '
                f'-p sensor_id:={sensor_id} -p flip_method:={flip_method} '
                f'-p width:={w} -p height:={h} -p fps:={fps}'
            )
            src_disp = rtsp_url if cam_type == 'rtsp' else (f'CSI-{sensor_id}' if cam_type == 'jetson_csi' else dev)
            label = f'真实摄像头驱动 [{cam_type}] ({src_disp} {w}x{h}@{fps}fps)'
            persisted = {
                'enabled': bool(cfg.get('enabled', True)),
                'camera_type': cam_type,
                'device': dev,
                'rtsp_url': rtsp_url,
                'sensor_id': sensor_id,
                'flip_method': flip_method,
                'width': w,
                'height': h,
                'fps': fps,
            }
        elif target == 'lidar':
            brand = cfg.get('brand', 'rplidar')
            port = cfg.get('port', '/dev/ttyUSB0')
            baud = int(cfg.get('baudrate', 115200))
            script = os.path.join(HW_DIR, 'lidar_driver.py')
            cmd = f'python3 {script} --brand {brand} --port {port} --baudrate {baud}'
            label = f'真实激光雷达驱动 ({brand} @ {port})'
            persisted = {'enabled': bool(cfg.get('enabled', True)), 'brand': brand, 'port': port, 'baudrate': baud}
        else:
            proto = cfg.get('protocol', 'uart')
            port = cfg.get('port', '/dev/ttyTHS0')
            baud = int(cfg.get('baudrate', 115200))
            script = os.path.join(HW_DIR, 'chassis_driver.py')
            cmd = f'python3 {script} --ros-args -p protocol:={proto} -p port:={port} -p baudrate:={baud}'
            label = f'真实车身底盘驱动 ({proto} @ {port})'
            persisted = {'enabled': bool(cfg.get('enabled', True)), 'protocol': proto, 'port': port, 'baudrate': baud}

        update_hw_target_config(target, persisted)

        full_cmd = f'source /opt/ros/foxy/setup.bash && source {WS_DIR}/install/setup.bash && {cmd}'
        with open(f'/tmp/yardbot_hw_{target}.log', 'w') as log_f:
            p = subprocess.Popen(
                ['bash', '-c', full_cmd],
                env=env,
                preexec_fn=os.setsid,
                stdout=log_f,
                stderr=subprocess.STDOUT,
            )
        with self.lock:
            self.hw_procs[target] = p
        self.bridge.add_event({'type': 'hardware', 'level': 'success', 'message': f'已启动 {label}', 'time': time.strftime('%H:%M:%S')})
        return True, f'已启动 {label}'

    def bringup_all_hw(self, override_cfg: dict = None):
        merged = load_hw_config()
        explicit_targets = None
        if isinstance(override_cfg, dict):
            src = override_cfg.get('config') if isinstance(override_cfg.get('config'), dict) else override_cfg
            for t in HW_TARGETS:
                if isinstance(src.get(t), dict):
                    merged[t].update({k: v for k, v in src[t].items() if k != 'target'})
            if isinstance(override_cfg.get('targets'), list):
                explicit_targets = [t for t in override_cfg['targets'] if t in HW_TARGETS]

        targets = explicit_targets if explicit_targets is not None else [
            t for t in HW_TARGETS if merged.get(t, {}).get('enabled', True)
        ]
        results = {}
        all_ok = True
        for t in targets:
            ok, msg = self.start_hw(t, merged.get(t, {}))
            results[t] = {'ok': ok, 'message': msg}
            if not ok:
                all_ok = False
        summary = f'已一键启动 {len(targets)} 路硬件驱动（{", ".join(targets)}）' if targets else '当前配置无启用的硬件驱动'
        return all_ok, results, summary


def get_jetson_sysinfo():
    """Fast lightweight Jetson CPU/RAM/Temp telemetry without spawning tegrastats."""
    info = {'ram_used_mb': 0, 'ram_total_mb': 6833, 'cpu_temp_c': 0.0, 'load1': 0.0}
    try:
        with open('/proc/meminfo') as f:
            mem = {}
            for line in f:
                k, v = line.split(':', 1)
                mem[k.strip()] = int(v.strip().split()[0])
            tot = mem.get('MemTotal', 0) // 1024
            avail = mem.get('MemAvailable', 0) // 1024
            info['ram_total_mb'] = tot
            info['ram_used_mb'] = max(0, tot - avail)
    except Exception:
        pass
    try:
        info['load1'] = round(os.getloadavg()[0], 2)
    except Exception:
        pass
    try:
        for z in glob.glob('/sys/devices/virtual/thermal/thermal_zone*/temp'):
            with open(z, 'r', encoding='utf-8') as f:
                t = int(f.read().strip()) / 1000.0
            if 15.0 < t < 95.0:
                info['cpu_temp_c'] = round(t, 1)
                break
    except Exception:
        pass
    return info


def list_saved_maps():
    maps = []
    for ypath in sorted(glob.glob(os.path.join(MAPS_DIR, '*.yaml'))):
        name = os.path.splitext(os.path.basename(ypath))[0]
        try:
            with open(ypath) as f:
                meta = yaml.safe_load(f)
            pgm = meta.get('image', f'{name}.pgm')
            if not os.path.isabs(pgm):
                pgm = os.path.join(MAPS_DIR, pgm)
            w, h = 0, 0
            if os.path.exists(pgm):
                with PILImage.open(pgm) as im:
                    w, h = im.size
            maps.append({
                'name': name,
                'width': w,
                'height': h,
                'resolution': float(meta.get('resolution', 0.05)),
                'origin': meta.get('origin', [0.0, 0.0, 0.0]),
                'png_url': f'/api/v1/maps/{urllib.parse.quote(name)}.png',
            })
        except Exception:
            pass
    return maps


def render_map_png(name: str):
    safe_name = safe_basename(name)
    if not safe_name or safe_name != name:
        return None
    ypath = os.path.join(MAPS_DIR, f'{safe_name}.yaml')
    if not os.path.exists(ypath):
        return None
    with open(ypath) as f:
        meta = yaml.safe_load(f)
    pgm = meta.get('image', f'{safe_name}.pgm')
    if not os.path.isabs(pgm):
        pgm = os.path.join(MAPS_DIR, os.path.basename(pgm))
    if not os.path.exists(pgm):
        return None
    raw = PILImage.open(pgm).convert('L')
    arr = np.array(raw)
    rgb = np.full((arr.shape[0], arr.shape[1], 3), (120, 134, 148), dtype=np.uint8)
    rgb[arr > 220] = (242, 245, 248)
    rgb[arr < 100] = (20, 26, 36)
    buf = io.BytesIO()
    PILImage.fromarray(rgb).save(buf, format='PNG')
    return buf.getvalue()


def make_placeholder_jpeg(text: str = 'Waiting for Robot Camera Stream...'):
    if hasattr(cv2, 'putText') and hasattr(cv2, 'imencode'):
        img = np.full((360, 480, 3), (20, 26, 38), dtype=np.uint8)
        cv2.putText(img, text, (40, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (140, 165, 195), 2, cv2.LINE_AA)
        _, jpg = cv2.imencode('.jpg', img)
        return jpg.tobytes()
    buf = io.BytesIO()
    PILImage.new('RGB', (480, 360), (20, 26, 38)).save(buf, format='JPEG')
    return buf.getvalue()


# Globals initialized in main()
FACE_ENGINE = None
ROS_BRIDGE = None
PROC_CTRL = None


def _proxy_to_dev_frontend(full_path: str, request: Request) -> Response:
    """Optional single-port reverse proxy to Vite dev server when YARDBOT_FRONTEND_DEV_URL is set."""
    target = f"{FRONTEND_DEV_URL}/{full_path.lstrip('/')}"
    if request.url.query:
        target = f"{target}?{request.url.query}"
    req = urllib.request.Request(target, method=request.method)
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            ctype = resp.headers.get('Content-Type', 'application/octet-stream')
            return Response(content=resp.read(), status_code=resp.status, media_type=ctype)
    except urllib.error.HTTPError as he:
        return Response(content=he.read(), status_code=he.code)
    except Exception as exc:
        return JSONResponse({'ok': False, 'error': f'前端开发代理连接失败 ({FRONTEND_DEV_URL}): {exc}'}, status_code=502)


def _serve_frontend_asset(rel_path: str) -> Response:
    """Serve compiled React SPA from frontend/dist (single-port static hosting)."""
    root = os.path.realpath(FRONTEND_DIST_DIR)
    if not os.path.isdir(root):
        return JSONResponse(
            {'ok': False, 'error': '前端尚未构建，请运行 cd src/yardbot_web/frontend && npm run build'},
            status_code=503,
        )
    clean = (rel_path or '').lstrip('/')
    if not clean:
        index_path = os.path.join(root, 'index.html')
        if os.path.isfile(index_path):
            return FileResponse(index_path, headers={'Cache-Control': 'no-cache'})
        return JSONResponse({'ok': False, 'error': 'index.html not found'}, status_code=404)

    candidate = os.path.realpath(os.path.join(root, clean))
    if not (candidate == root or candidate.startswith(root + os.sep)):
        return JSONResponse({'ok': False, 'error': 'invalid static path'}, status_code=400)
    if os.path.isfile(candidate):
        cache_hdr = 'public, max-age=31536000, immutable' if clean.startswith('assets/') else 'no-cache'
        return FileResponse(candidate, headers={'Cache-Control': cache_hdr})

    # Hash router SPA fallback for root-like navigation; 404 for missing asset files
    if '.' in os.path.basename(clean):
        return JSONResponse({'ok': False, 'error': 'asset not found'}, status_code=404)
    index_path = os.path.join(root, 'index.html')
    if os.path.isfile(index_path):
        return FileResponse(index_path, headers={'Cache-Control': 'no-cache'})
    return JSONResponse({'ok': False, 'error': 'not found'}, status_code=404)


app = FastAPI(
    title='YardBot ROS 2 Console API',
    description='单端口 ROS 2 院子自主建图、Nav2 避障巡逻、人脸识别打招呼与万能传感器探测后端（前端采用 /#/ Hash 路由，接口统一 /api/v1/*）',
    version='2.0.0',
)


@app.exception_handler(Exception)
async def global_exception_handler(request: Request, exc: Exception):
    return JSONResponse({'ok': False, 'error': str(exc)}, status_code=500)


api_v1 = APIRouter(prefix='/api/v1', tags=['YardBot v1'])


@api_v1.get('/health')
def api_health():
    return {'ok': True, 'service': 'yardbot-fastapi', 'api_version': 'v1'}


def _build_state_payload() -> Dict[str, Any]:
    with ROS_BRIDGE.lock:
        pose = dict(ROS_BRIDGE.robot_pose)
        cats = list(ROS_BRIDGE.cats.values())
        scan = list(ROS_BRIDGE.scan_points)
        plan = list(ROS_BRIDGE.global_plan)
        trail = list(ROS_BRIDGE.trail)
        live_meta = ROS_BRIDGE.live_map_meta
        map_stats = dict(ROS_BRIDGE.map_stats)
        evts = list(ROS_BRIDGE.events)[:25]
    return {
        'mode': PROC_CTRL.mode,
        'active_stack': PROC_CTRL.active_stack,
        'active_map': PROC_CTRL.active_map,
        'patrol_running': ROS_BRIDGE.patrol_running,
        'patrol_status': ROS_BRIDGE.patrol_status,
        'current_wp_idx': ROS_BRIDGE.current_wp_idx,
        'planner_id': getattr(ROS_BRIDGE, 'planner_id', 'GridBased'),
        'controller_id': getattr(ROS_BRIDGE, 'controller_id', 'FollowPath'),
        'nav_algorithms': {
            'planners': [
                {'id': 'GridBased', 'name': 'NavFn A*（启发式快速规划 · 默认）'},
                {'id': 'Dijkstra', 'name': 'NavFn Dijkstra（经典全局最优最短路）'},
            ],
            'controllers': [
                {'id': 'FollowPath', 'name': 'DWB 动态窗口法（强动态避障/绕猫 · 默认）'},
                {'id': 'RPP', 'name': 'Regulated Pure Pursuit（纯追踪平滑巡逻/低算力）'},
            ],
        },
        'greet_enabled': bool(getattr(FACE_ENGINE, 'greet_enabled', True)),
        'tts_enabled': bool(getattr(FACE_ENGINE, 'tts_enabled', True)),
        'match_threshold': float(getattr(FACE_ENGINE, 'threshold', 0.45)),
        'face_backend': FACE_ENGINE.backend_label if isinstance(getattr(FACE_ENGINE, 'backend_label', None), str) else 'InsightFace ArcFace (512-D ONNX)',
        'face_algorithm': getattr(FACE_ENGINE, 'backend', 'yunet_arcface') if isinstance(getattr(FACE_ENGINE, 'backend', None), str) else 'yunet_arcface',
        'face_algorithms': (
            FACE_ENGINE.available_algorithms()
            if isinstance(FACE_ENGINE, FaceEngine)
            else []
        ),
        'sensors': ROS_BRIDGE.probe_sensors(PROC_CTRL.mode),
        'sys': get_jetson_sysinfo(),
        'robot_pose': pose,
        'cats': cats,
        'scan_points': scan,
        'global_plan': plan,
        'trail': trail,
        'live_map_meta': live_meta,
        'map_stats': map_stats,
        'events': evts,
    }


def _run_scheduled_patrol_tick(now: Optional[float] = None) -> bool:
    """Evaluate scheduled patrol rules once; returns True if patrol was started."""
    global _LAST_SCHEDULED_PATROL_TS
    if ROS_BRIDGE is None or PROC_CTRL is None:
        return False
    cfg = load_alerts_config()
    if not cfg.get('schedule_enabled'):
        return False
    if ROS_BRIDGE.patrol_running:
        return False
    waypoints = cfg.get('schedule_waypoints') or []
    if not waypoints:
        return False
    interval_min = max(1, int(cfg.get('schedule_interval_min', 30)))
    interval_sec = interval_min * 60.0
    cur = time.time() if now is None else float(now)
    if _LAST_SCHEDULED_PATROL_TS > 0.0 and (cur - _LAST_SCHEDULED_PATROL_TS) < interval_sec:
        return False
    _LAST_SCHEDULED_PATROL_TS = cur
    ok, _msg = ROS_BRIDGE.start_patrol_thread(waypoints, loop_patrol=False)
    if ok:
        ROS_BRIDGE.add_event({
            'type': 'patrol',
            'level': 'info',
            'message': f'定时巡逻已自动触发（间隔 {interval_min} 分钟，共 {len(waypoints)} 个航点）',
            'time': time.strftime('%H:%M:%S'),
        })
    return bool(ok)


def _patrol_scheduler_loop(stop_event: Optional[threading.Event] = None, poll_interval: float = 5.0):
    """Background daemon loop that triggers scheduled patrols when enabled and idle."""
    while stop_event is None or not stop_event.is_set():
        try:
            _run_scheduled_patrol_tick()
        except Exception:
            pass
        if stop_event is not None:
            stop_event.wait(poll_interval)
        else:
            time.sleep(poll_interval)


def run_system_checkup() -> Dict[str, Any]:
    """Perform one-click Jetson / ROS 2 / AI models / hardware permissions health checkup."""
    checks: List[Dict[str, str]] = []

    # 1. ROS 2 Foxy environment
    ros_setup = '/opt/ros/foxy/setup.bash'
    if os.path.isfile(ros_setup):
        checks.append({
            'id': 'ros2_foxy',
            'name': 'ROS 2 Foxy 环境',
            'status': 'ok',
            'detail': f'已检测到 {ros_setup}',
            'fix_hint': '',
        })
    else:
        checks.append({
            'id': 'ros2_foxy',
            'name': 'ROS 2 Foxy 环境',
            'status': 'error',
            'detail': f'未找到 {ros_setup}',
            'fix_hint': '请安装 ROS 2 Foxy (ros-foxy-desktop) 并确认 /opt/ros/foxy/setup.bash 存在',
        })

    # 2. RMW CycloneDDS
    rmw_env = os.environ.get('RMW_IMPLEMENTATION', '')
    cyclone_installed = (
        os.path.isdir('/opt/ros/foxy/share/rmw_cyclonedds_cpp')
        or os.path.isfile('/opt/ros/foxy/lib/librmw_cyclonedds_cpp.so')
    )
    if rmw_env == 'rmw_cyclonedds_cpp' or cyclone_installed:
        detail = f'RMW_IMPLEMENTATION={rmw_env}' if rmw_env else '已检测到 rmw_cyclonedds_cpp 插件'
        checks.append({
            'id': 'rmw_cyclonedds',
            'name': 'RMW CycloneDDS 通信中间件',
            'status': 'ok',
            'detail': detail,
            'fix_hint': '',
        })
    else:
        checks.append({
            'id': 'rmw_cyclonedds',
            'name': 'RMW CycloneDDS 通信中间件',
            'status': 'warn',
            'detail': f'当前 RMW_IMPLEMENTATION="{rmw_env or "未设置"}" 且未检测到 rmw_cyclonedds_cpp',
            'fix_hint': '执行 sudo apt install ros-foxy-rmw-cyclonedds-cpp 并设置 export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
        })

    # 3. Deep learning face models (YuNet + SFace)
    model_dirs = [
        os.path.join(WS_DIR, 'models'),
        os.path.join(os.path.dirname(os.path.dirname(BASE_DIR)), 'models'),
        os.path.join(BASE_DIR, 'models'),
    ]
    found_dir = None
    for mdir in model_dirs:
        yn = os.path.join(mdir, 'face_detection_yunet_2023mar.onnx')
        sf = os.path.join(mdir, 'face_recognition_sface_2021dec.onnx')
        if os.path.isfile(yn) and os.path.isfile(sf):
            found_dir = mdir
            break
    if found_dir:
        checks.append({
            'id': 'face_models',
            'name': '深度学习人脸模型 (YuNet + SFace)',
            'status': 'ok',
            'detail': f'ONNX 模型就绪 ({found_dir})',
            'fix_hint': '',
        })
    else:
        checks.append({
            'id': 'face_models',
            'name': '深度学习人脸模型 (YuNet + SFace)',
            'status': 'warn',
            'detail': '未找到 face_detection_yunet_2023mar.onnx 或 face_recognition_sface_2021dec.onnx（已降级 Haar+HOG）',
            'fix_hint': '将 face_detection_yunet_2023mar.onnx 与 face_recognition_sface_2021dec.onnx 放入 models/ 目录',
        })

    # 4. Hardware serial & camera permissions
    perm_issues: List[str] = []
    sniff_err = ''
    if hardware_sniffer and hasattr(hardware_sniffer, 'sniff_all'):
        try:
            report = hardware_sniffer.sniff_all()
            if isinstance(report, dict):
                summary = report.get('summary') if isinstance(report.get('summary'), dict) else {}
                raw_issues = summary.get('permission_issues')
                if raw_issues is None:
                    raw_issues = report.get('permission_issues')
                if isinstance(raw_issues, list):
                    perm_issues = [str(x) for x in raw_issues if x]
        except Exception as exc:
            sniff_err = str(exc)
    if sniff_err:
        checks.append({
            'id': 'hardware_permissions',
            'name': '硬件串口与摄像头权限',
            'status': 'warn',
            'detail': f'硬件探测异常: {sniff_err}',
            'fix_hint': '检查 /dev/video* 与 /dev/ttyUSB* 设备权限',
        })
    elif perm_issues:
        checks.append({
            'id': 'hardware_permissions',
            'name': '硬件串口与摄像头权限',
            'status': 'warn',
            'detail': f'以下设备无读写权限: {", ".join(perm_issues)}',
            'fix_hint': '执行 sudo usermod -aG dialout,video $USER 后重新登录',
        })
    else:
        checks.append({
            'id': 'hardware_permissions',
            'name': '硬件串口与摄像头权限',
            'status': 'ok',
            'detail': '串口与摄像头设备权限正常（无权限受限设备）',
            'fix_hint': '',
        })

    # 5. Jetson memory usage (/proc/meminfo)
    mem_status = 'ok'
    mem_detail = '无法读取 /proc/meminfo'
    mem_hint = ''
    try:
        mem = {}
        with open('/proc/meminfo', 'r', encoding='utf-8') as f:
            for line in f:
                if ':' in line:
                    k, v = line.split(':', 1)
                    parts = v.strip().split()
                    if parts:
                        mem[k.strip()] = int(parts[0])
        tot_mb = mem.get('MemTotal', 0) // 1024
        avail_mb = mem.get('MemAvailable', 0) // 1024
        used_mb = max(0, tot_mb - avail_mb)
        used_pct = round((used_mb / tot_mb) * 100.0, 1) if tot_mb > 0 else 0.0
        mem_detail = f'已用 {used_mb} / {tot_mb} MB ({used_pct}%)'
        if used_pct >= 92.0:
            mem_status = 'error'
            mem_hint = '内存使用率过高，建议关闭多余进程或增大 Swap 分区'
        elif used_pct >= 80.0:
            mem_status = 'warn'
            mem_hint = '内存占用较高，建议避免同时开启 Gazebo GUI 与 RViz2'
    except Exception as exc:
        mem_status = 'warn'
        mem_detail = f'读取内存信息失败: {exc}'
        mem_hint = '检查 /proc/meminfo 可读性'
    checks.append({
        'id': 'memory',
        'name': 'Jetson 内存使用率',
        'status': mem_status,
        'detail': mem_detail,
        'fix_hint': mem_hint,
    })

    # 6. Jetson disk free space (shutil.disk_usage)
    disk_status = 'ok'
    disk_detail = ''
    disk_hint = ''
    try:
        disk_target = WS_DIR if os.path.exists(WS_DIR) else '/'
        usage = shutil.disk_usage(disk_target)
        free_gb = round(usage.free / (1024.0 ** 3), 2)
        total_gb = round(usage.total / (1024.0 ** 3), 2)
        used_pct = round((usage.used / usage.total) * 100.0, 1) if usage.total > 0 else 0.0
        disk_detail = f'剩余 {free_gb} GB / 共 {total_gb} GB (已用 {used_pct}%)'
        if free_gb < 2.0 or used_pct >= 95.0:
            disk_status = 'error'
            disk_hint = '磁盘剩余空间严重不足，请清理 /tmp 日志、ROS 2 日志或旧地图文件'
        elif free_gb < 5.0 or used_pct >= 85.0:
            disk_status = 'warn'
            disk_hint = '磁盘剩余空间偏低，建议定期清理日志与缓存'
    except Exception as exc:
        disk_status = 'warn'
        disk_detail = f'磁盘检查失败: {exc}'
        disk_hint = '检查工作目录磁盘挂载状态'
    checks.append({
        'id': 'disk',
        'name': 'Jetson 磁盘剩余空间',
        'status': disk_status,
        'detail': disk_detail,
        'fix_hint': disk_hint,
    })

    # 7. CPU temperature & load (get_jetson_sysinfo)
    sysinfo = get_jetson_sysinfo()
    temp_c = float(sysinfo.get('cpu_temp_c', 0.0) or 0.0)
    load1 = float(sysinfo.get('load1', 0.0) or 0.0)
    cpu_status = 'ok'
    cpu_hint = ''
    if temp_c >= 80.0 or load1 >= 8.0:
        cpu_status = 'error'
        cpu_hint = 'CPU 温度或负载过高，请检查 Jetson 散热风扇并降低仿真/推理负载'
    elif temp_c >= 70.0 or load1 >= 4.0:
        cpu_status = 'warn'
        cpu_hint = 'CPU 温度或负载偏高，建议确认散热良好'
    temp_str = f'{temp_c:.1f}°C' if temp_c > 0 else 'N/A'
    checks.append({
        'id': 'cpu_thermal',
        'name': 'CPU 温度与负载',
        'status': cpu_status,
        'detail': f'温度: {temp_str} · 1分钟负载: {load1:.2f}',
        'fix_hint': cpu_hint,
    })

    statuses = {c['status'] for c in checks}
    if 'error' in statuses:
        overall = 'error'
    elif 'warn' in statuses:
        overall = 'warn'
    else:
        overall = 'ok'

    return {
        'ok': True,
        'overall': overall,
        'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
        'checks': checks,
    }


@api_v1.get('/state')
def api_state():
    return _build_state_payload()


@api_v1.websocket('/ws/state')
async def api_ws_state(websocket: WebSocket):
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(_build_state_payload())
            try:
                msg = await asyncio.wait_for(websocket.receive(), timeout=0.25)
                if isinstance(msg, dict) and msg.get('type') == 'websocket.disconnect':
                    break
            except asyncio.TimeoutError:
                pass
    except WebSocketDisconnect:
        return
    except Exception:
        return


@api_v1.get('/system/checkup')
def api_system_checkup():
    return run_system_checkup()


@api_v1.post('/tts/test')
def api_tts_test(body: Dict[str, Any]):
    text = str(body.get('text') or '你好，欢迎回家').strip() or '你好，欢迎回家'
    engine = speak_text_async(text)
    return {'ok': True, 'engine': engine, 'text': text}


@api_v1.get('/alerts/config')
def api_get_alerts_config():
    return {'ok': True, 'config': load_alerts_config()}


@api_v1.post('/alerts/config')
def api_set_alerts_config(body: Dict[str, Any]):
    saved = save_alerts_config(body)
    return {'ok': True, 'config': saved}


@api_v1.get('/events/snapshots')
def api_list_event_snapshots():
    return {'ok': True, 'snapshots': load_event_snapshots()}


@api_v1.get('/events/snapshots/{filename:path}')
def api_get_event_snapshot(filename: str):
    raw_fname = urllib.parse.unquote(filename)
    fname = os.path.basename(raw_fname)
    if not fname or fname in ('.', '..') or fname != raw_fname or '/' in raw_fname or '\\' in raw_fname:
        return JSONResponse({'ok': False, 'error': 'invalid snapshot filename'}, status_code=400)
    fpath = os.path.join(EVENT_SNAP_DIR, fname)
    if os.path.isfile(fpath):
        return FileResponse(fpath, media_type='image/jpeg', headers={'Cache-Control': 'no-cache'})
    return JSONResponse({'ok': False, 'error': 'snapshot not found'}, status_code=404)


@api_v1.delete('/events/snapshots')
def api_clear_event_snapshots():
    clear_event_snapshots()
    return {'ok': True, 'snapshots': []}


@api_v1.get('/sensors')
def api_sensors():
    return {'mode': PROC_CTRL.mode, 'sensors': ROS_BRIDGE.probe_sensors(PROC_CTRL.mode)}


@api_v1.post('/mode')
def api_set_mode(body: Dict[str, Any]):
    mode = body.get('mode', 'sim')
    if mode not in ('sim', 'real'):
        return JSONResponse({'ok': False, 'error': 'mode must be sim or real'}, status_code=400)
    if mode != PROC_CTRL.mode:
        PROC_CTRL.stop_all()
        PROC_CTRL.mode = mode
        ROS_BRIDGE.add_event({
            'type': 'system', 'level': 'info',
            'message': f'已切换运行模式：{"仿真模式 (Gazebo)" if mode == "sim" else "物理世界 (真机传感器)"}',
            'time': time.strftime('%H:%M:%S'),
        })
    return {'ok': True, 'mode': PROC_CTRL.mode, 'sensors': ROS_BRIDGE.probe_sensors(PROC_CTRL.mode)}


@api_v1.post('/stack/stop')
def api_stack_stop():
    PROC_CTRL.stop_all()
    return {'ok': True, 'message': '已停止所有任务栈'}


# ---------------- Hardware Sniffer & Drivers ----------------
@api_v1.get('/hardware/sniff')
def api_hw_sniff():
    data = hardware_sniffer.sniff_all() if hardware_sniffer else {'cameras': [], 'lidars': [], 'chassis': []}
    data['running'] = PROC_CTRL.hw_status()
    return data


@api_v1.get('/hardware/ai_prompt')
def api_hw_ai_prompt(goal: str = Query(default='')):
    report = hardware_sniffer.sniff_all() if hardware_sniffer else {'cameras': [], 'lidars': [], 'chassis': []}
    if hardware_sniffer and hasattr(hardware_sniffer, 'generate_ai_prompt'):
        prompt = hardware_sniffer.generate_ai_prompt(report, load_hw_config(), user_goal=goal)
    else:
        prompt = json.dumps(report, ensure_ascii=False, indent=2)
    return {'ok': True, 'prompt': prompt, 'summary': report.get('summary', {})}


@api_v1.get('/hardware/config')
def api_hw_get_config():
    return {'ok': True, 'config': load_hw_config()}


@api_v1.post('/hardware/config')
def api_hw_set_config(body: Dict[str, Any]):
    if body.get('target') in HW_TARGETS:
        saved = update_hw_target_config(body['target'], body)
    else:
        saved = save_hw_config(body)
    return {'ok': True, 'config': saved}


@api_v1.get('/hardware/logs/{target:path}')
def api_hw_logs(target: str, lines: int = Query(default=80)):
    raw_target = urllib.parse.unquote(target).strip('/')
    clean_name = os.path.basename(raw_target)
    log_path = get_log_path(raw_target)
    if not log_path:
        return JSONResponse({'ok': False, 'target': clean_name, 'error': f'unsupported log target: {clean_name}', 'lines': []}, status_code=400)
    return {'ok': True, 'target': clean_name, 'lines': read_tail_lines(log_path, max_lines=lines)}


@api_v1.post('/hardware/start')
def api_hw_start(body: Dict[str, Any]):
    ok, msg = PROC_CTRL.start_hw(body.get('target', ''), body)
    return {'ok': ok, 'message': msg, 'running': PROC_CTRL.hw_status()}


@api_v1.post('/hardware/stop')
def api_hw_stop(body: Dict[str, Any]):
    ok, msg = PROC_CTRL.stop_hw(body.get('target', ''))
    return {'ok': ok, 'message': msg, 'running': PROC_CTRL.hw_status()}


@api_v1.post('/hardware/bringup_all')
def api_hw_bringup_all(body: Dict[str, Any]):
    ok, results, msg = PROC_CTRL.bringup_all_hw(body)
    return {'ok': ok, 'message': msg, 'results': results, 'running': PROC_CTRL.hw_status()}


@api_v1.post('/hardware/stop_all')
def api_hw_stop_all():
    ok, msg = PROC_CTRL.stop_all_hw()
    return {'ok': ok, 'message': msg, 'running': PROC_CTRL.hw_status()}


@api_v1.post('/hardware/diff/baseline')
def api_hw_diff_baseline():
    global _SNIFF_BASELINE
    snap = hardware_sniffer.sniff_all() if hardware_sniffer else {'cameras': [], 'lidars': [], 'chassis': []}
    with _SNIFF_BASELINE_LOCK:
        _SNIFF_BASELINE = snap
    return {'ok': True, 'timestamp': snap.get('timestamp', ''), 'summary': snap.get('summary', {})}


@api_v1.post('/hardware/diff/compare')
def api_hw_diff_compare():
    with _SNIFF_BASELINE_LOCK:
        base = _SNIFF_BASELINE
    if base is None:
        return JSONResponse({'ok': False, 'error': '请先点击「① 插线前拍快照」再插入传感器对比'}, status_code=400)
    after = hardware_sniffer.sniff_all() if hardware_sniffer else {'cameras': [], 'lidars': [], 'chassis': []}
    diff = hardware_sniffer.diff_snapshots(base, after) if (hardware_sniffer and hasattr(hardware_sniffer, 'diff_snapshots')) else {'added': [], 'removed': [], 'summary': ''}
    return {'ok': True, 'diff': diff, 'after': after}


def run_hardware_verify() -> Dict[str, Any]:
    """One-click physical/sim integration readiness check across /scan, /odom, /camera, Nav2, and 3 drivers."""
    mode = PROC_CTRL.mode if PROC_CTRL is not None else 'sim'
    hw_running = PROC_CTRL.hw_status() if PROC_CTRL is not None else {k: False for k in HW_TARGETS}

    hz_fn = getattr(ROS_BRIDGE, '_hz', None) if ROS_BRIDGE is not None else None
    scan_hz = float(hz_fn(getattr(ROS_BRIDGE, 'ts_scan', []))) if callable(hz_fn) else 0.0
    odom_hz = float(hz_fn(getattr(ROS_BRIDGE, 'ts_odom', []))) if callable(hz_fn) else 0.0
    cam_hz = float(hz_fn(getattr(ROS_BRIDGE, 'ts_cam', []))) if callable(hz_fn) else 0.0
    scan_beams = int(getattr(ROS_BRIDGE, 'scan_beams', 0) or 0) if ROS_BRIDGE is not None else 0
    cam_res = str(getattr(ROS_BRIDGE, 'cam_res', '') or '') if ROS_BRIDGE is not None else ''

    plan_client = getattr(ROS_BRIDGE, 'plan_client', None) if ROS_BRIDGE is not None else None
    follow_client = getattr(ROS_BRIDGE, 'follow_client', None) if ROS_BRIDGE is not None else None
    nav2_ready = bool(
        plan_client is not None
        and follow_client is not None
        and hasattr(plan_client, 'server_is_ready')
        and hasattr(follow_client, 'server_is_ready')
        and plan_client.server_is_ready()
        and follow_client.server_is_ready()
    )

    drivers_ok = all(bool(hw_running.get(k, False)) for k in HW_TARGETS)
    drivers_detail = (
        f"相机:{'运行中' if hw_running.get('camera') else '未运行'} · "
        f"雷达:{'运行中' if hw_running.get('lidar') else '未运行'} · "
        f"底盘:{'运行中' if hw_running.get('chassis') else '未运行'}"
    )

    items: List[Dict[str, Any]] = [
        {
            'id': 'scan',
            'name': '2D 激光雷达话题 (/scan)',
            'ok': scan_hz > 0.0,
            'detail': f'在线 · {scan_hz} Hz · {scan_beams} 线' if scan_hz > 0.0 else '未检测到 /scan 实时数据 (0 Hz)',
            'action_hint': '' if scan_hz > 0.0 else (
                '请在「硬件接入」启动激光雷达驱动并检查 /dev/ttyUSB* 连接' if mode == 'real' else '请先启动仿真建图或仿真导航以发布 /scan'
            ),
        },
        {
            'id': 'odom',
            'name': '底盘里程计话题 (/odom)',
            'ok': odom_hz > 0.0,
            'detail': f'在线 · {odom_hz} Hz' if odom_hz > 0.0 else '未检测到 /odom 实时数据 (0 Hz)',
            'action_hint': '' if odom_hz > 0.0 else (
                '请在「硬件接入」启动底盘驱动并确认串口/CAN 通信正常' if mode == 'real' else '请先启动仿真建图或仿真导航以发布 /odom'
            ),
        },
        {
            'id': 'camera',
            'name': '前置 RGB 相机话题 (/camera)',
            'ok': cam_hz > 0.0,
            'detail': (f'在线 · {cam_hz} Hz' + (f' · {cam_res}' if cam_res else '')) if cam_hz > 0.0 else '未检测到相机图像流 (0 Hz)',
            'action_hint': '' if cam_hz > 0.0 else (
                '请在「硬件接入」启动摄像头驱动并检查 /dev/video* 权限' if mode == 'real' else '请先启动仿真导航以开启前置相机流'
            ),
        },
        {
            'id': 'nav2',
            'name': 'Nav2 导航服务 (compute_path / follow_path)',
            'ok': nav2_ready,
            'detail': 'ComputePathToPose 与 FollowPath Action 服务均已就绪' if nav2_ready else 'Nav2 Action 服务未就绪',
            'action_hint': '' if nav2_ready else '请前往「巡逻导航」页面启动 Nav2 导航栈',
        },
        {
            'id': 'drivers',
            'name': '三路硬件驱动运行状态 (相机/雷达/底盘)',
            'ok': drivers_ok,
            'detail': drivers_detail,
            'action_hint': '' if drivers_ok else (
                '可点击「一键启动全部驱动」拉起未运行的硬件驱动' if mode == 'real' else '当前为仿真模式，无需启动真机硬件驱动'
            ),
        },
    ]

    ready_for_mapping = bool(scan_hz > 0.0 and odom_hz > 0.0)
    ready_for_navigation = bool(scan_hz > 0.0 and odom_hz > 0.0 and nav2_ready)

    if ready_for_navigation and cam_hz > 0.0:
        summary = '全部核心传感器与 Nav2 服务已就绪，可进行建图、自主导航巡逻与人脸迎宾'
    elif ready_for_navigation:
        summary = '激光、里程计与 Nav2 已就绪，可进行建图与自主导航（相机未在线，人脸迎宾暂不可用）'
    elif ready_for_mapping:
        summary = '激光与里程计话题在线，已满足建图条件（Nav2 尚未就绪，暂不可自主导航）'
    else:
        summary = '核心传感器话题未就绪，请按各项提示启动硬件驱动或仿真任务栈'

    return {
        'ok': True,
        'mode': mode,
        'ready_for_mapping': ready_for_mapping,
        'ready_for_navigation': ready_for_navigation,
        'summary': summary,
        'items': items,
    }


@api_v1.get('/hardware/verify')
def api_hw_verify():
    return run_hardware_verify()


@api_v1.post('/hardware/auto_apply')
def api_hw_auto_apply():
    snap = hardware_sniffer.sniff_all() if hardware_sniffer else {'cameras': [], 'lidars': [], 'chassis': []}
    rec = snap.get('recommended_config') or {}
    to_save = {k: rec[k] for k in HW_TARGETS if isinstance(rec.get(k), dict)}
    saved = save_hw_config(to_save) if to_save else load_hw_config()
    reasons = rec.get('reasons') or []
    msg = '已自动填入推荐配置：' + '；'.join(reasons) if reasons else '未检测到可自动填入的物理设备，请先插入传感器后重试'
    return {'ok': bool(to_save), 'config': saved, 'recommended': rec, 'message': msg}


# ---------------- Mapping & Maps ----------------
@api_v1.post('/mapping/start')
def api_mapping_start(body: Dict[str, Any]):
    ok, msg = PROC_CTRL.start_mapping(auto_drive=bool(body.get('auto_drive', True)))
    return {'ok': ok, 'message': msg}


@api_v1.post('/mapping/save')
def api_mapping_save(body: Dict[str, Any]):
    ok, msg, saved_name = PROC_CTRL.save_map(body.get('name', 'courtyard_map'))
    return {'ok': ok, 'message': msg, 'name': saved_name}


@api_v1.post('/teleop')
def api_teleop(body: Dict[str, Any]):
    ROS_BRIDGE.send_teleop(body.get('vx', 0.0), body.get('wz', 0.0))
    return {'ok': True}


@api_v1.get('/maps')
def api_list_maps():
    return {'active_map': PROC_CTRL.active_map, 'maps': list_saved_maps()}


@api_v1.get('/map/live.png')
def api_live_map_png():
    with ROS_BRIDGE.lock:
        png = ROS_BRIDGE.live_map_png
    if png:
        return Response(content=png, media_type='image/png', headers={'Cache-Control': 'no-cache'})
    return JSONResponse({'error': 'waiting for live /map'}, status_code=404)


@api_v1.get('/maps/{map_name:path}/export')
def api_export_map_zip(map_name: str):
    raw_mname = urllib.parse.unquote(map_name)
    mname = safe_basename(raw_mname)
    if not mname or mname != raw_mname or '/' in raw_mname or '\\' in raw_mname:
        return JSONResponse({'ok': False, 'error': 'invalid map name'}, status_code=400)
    ypath = os.path.join(MAPS_DIR, f'{mname}.yaml')
    if not os.path.isfile(ypath):
        return JSONResponse({'ok': False, 'error': 'map not found'}, status_code=404)
    try:
        with open(ypath, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f) or {}
    except Exception:
        meta = {}
    pgm_ref = meta.get('image', f'{mname}.pgm')
    pgm_path = pgm_ref if os.path.isabs(pgm_ref) else os.path.join(MAPS_DIR, os.path.basename(str(pgm_ref)))
    if not os.path.isfile(pgm_path):
        return JSONResponse({'ok': False, 'error': 'map pgm file not found'}, status_code=404)
    png_bytes = render_map_png(mname)
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
        zf.write(ypath, arcname=f'{mname}.yaml')
        zf.write(pgm_path, arcname=f'{mname}.pgm')
        if png_bytes:
            zf.writestr(f'{mname}.png', png_bytes)
    return Response(
        content=buf.getvalue(),
        media_type='application/zip',
        headers={'Content-Disposition': f'attachment; filename="{mname}.zip"'},
    )


@api_v1.get('/maps/{map_name:path}.png')
def api_saved_map_png(map_name: str):
    raw_mname = urllib.parse.unquote(map_name)
    mname = os.path.basename(raw_mname)
    if not mname or mname in ('.', '..') or mname != raw_mname:
        return JSONResponse({'ok': False, 'error': 'invalid map name'}, status_code=400)
    png = render_map_png(mname)
    if png:
        return Response(content=png, media_type='image/png', headers={'Cache-Control': 'no-cache'})
    return JSONResponse({'error': 'map not found'}, status_code=404)


@api_v1.delete('/maps/{map_name:path}')
def api_delete_map(map_name: str):
    raw_mname = urllib.parse.unquote(map_name)
    mname = safe_basename(raw_mname)
    if not mname or mname != raw_mname or '/' in raw_mname or '\\' in raw_mname:
        return JSONResponse({'ok': False, 'error': 'invalid map name'}, status_code=400)
    if PROC_CTRL is not None and PROC_CTRL.active_stack == 'navigation' and PROC_CTRL.active_map == mname:
        return JSONResponse({'ok': False, 'error': f'当前正在使用地图 {mname} 进行导航，请先停止导航后再删除'}, status_code=400)

    ypath = os.path.join(MAPS_DIR, f'{mname}.yaml')
    pgm_default = os.path.join(MAPS_DIR, f'{mname}.pgm')
    png_path = os.path.join(MAPS_DIR, f'{mname}.png')
    candidates = [ypath, pgm_default, png_path]

    if os.path.isfile(ypath):
        try:
            with open(ypath, 'r', encoding='utf-8') as f:
                meta = yaml.safe_load(f) or {}
            img_ref = meta.get('image')
            if isinstance(img_ref, str) and img_ref.strip():
                ref_base = safe_basename(img_ref.strip())
                if ref_base:
                    ref_path = os.path.join(MAPS_DIR, ref_base)
                    if ref_path not in candidates:
                        candidates.append(ref_path)
        except Exception:
            pass

    existing = [p for p in candidates if os.path.isfile(p)]
    if not existing:
        return JSONResponse({'ok': False, 'error': 'map not found'}, status_code=404)
    for p in existing:
        try:
            os.remove(p)
        except OSError:
            pass
    if ROS_BRIDGE is not None:
        ROS_BRIDGE.add_event({
            'type': 'mapping',
            'level': 'info',
            'message': f'已安全删除地图：{mname}',
            'time': time.strftime('%H:%M:%S'),
        })
    return {'ok': True, 'deleted': mname, 'maps': list_saved_maps()}


# ---------------- Navigation & Routes ----------------
@api_v1.post('/nav/start')
def api_nav_start(body: Dict[str, Any]):
    mname = os.path.basename(str(body.get('map', PROC_CTRL.active_map)))
    ok, msg = PROC_CTRL.start_navigation(mname)
    return {'ok': ok, 'message': msg}


@api_v1.post('/nav/algo')
def api_nav_algo(body: Dict[str, Any]):
    valid_planners = {'GridBased', 'Dijkstra'}
    valid_controllers = {'FollowPath', 'RPP'}
    pid = body.get('planner_id')
    cid = body.get('controller_id')
    if pid in valid_planners:
        ROS_BRIDGE.planner_id = pid
    if cid in valid_controllers:
        ROS_BRIDGE.controller_id = cid
    ROS_BRIDGE.add_event({
        'type': 'navigation', 'level': 'info',
        'message': f'已切换导航算法：全局规划={ROS_BRIDGE.planner_id} · 局部避障={ROS_BRIDGE.controller_id}',
        'time': time.strftime('%H:%M:%S'),
    })
    return {'ok': True, 'planner_id': ROS_BRIDGE.planner_id, 'controller_id': ROS_BRIDGE.controller_id}


@api_v1.post('/nav/patrol')
def api_nav_patrol(body: Dict[str, Any]):
    if 'greet_enabled' in body:
        FACE_ENGINE.greet_enabled = bool(body['greet_enabled'])
    if 'match_threshold' in body:
        FACE_ENGINE.threshold = float(body['match_threshold'])
    if body.get('planner_id') in ('GridBased', 'Dijkstra'):
        ROS_BRIDGE.planner_id = body['planner_id']
    if body.get('controller_id') in ('FollowPath', 'RPP'):
        ROS_BRIDGE.controller_id = body['controller_id']
    # Auto-boot Nav2 stack if user clicked "开始巡逻" directly without clicking "启动导航" first
    if PROC_CTRL.active_stack != 'navigation':
        mname = os.path.basename(str(body.get('map', PROC_CTRL.active_map)))
        ok_nav, msg_nav = PROC_CTRL.start_navigation(mname)
        if not ok_nav:
            return {'ok': False, 'message': msg_nav}
    ok, msg = ROS_BRIDGE.start_patrol_thread(body.get('waypoints', []), loop_patrol=bool(body.get('loop', False)))
    return {'ok': ok, 'message': msg}


@api_v1.post('/nav/stop')
def api_nav_stop():
    ROS_BRIDGE.stop_patrol()
    return {'ok': True, 'message': '已急停'}


@api_v1.get('/routes')
def api_get_routes():
    if os.path.exists(ROUTES_FILE):
        try:
            with open(ROUTES_FILE, 'r', encoding='utf-8') as f:
                return json.load(f)
        except Exception:
            pass
    return {'routes': []}


@api_v1.post('/routes/save')
def api_save_routes(body: Dict[str, Any]):
    with open(ROUTES_FILE, 'w', encoding='utf-8') as f:
        json.dump({'routes': body.get('routes', [])}, f, ensure_ascii=False, indent=2)
    return {'ok': True}


# ---------------- Faces & Camera Stream ----------------
@api_v1.get('/faces')
def api_list_faces():
    return {
        'faces': FACE_ENGINE.list_faces(),
        'threshold': FACE_ENGINE.threshold,
        'greet_enabled': FACE_ENGINE.greet_enabled,
        'tts_enabled': getattr(FACE_ENGINE, 'tts_enabled', True),
        'backend': getattr(FACE_ENGINE, 'backend', 'haar_hog'),
        'backend_label': getattr(FACE_ENGINE, 'backend_label', 'Haar + CLAHE/HOG'),
        'algorithms': FACE_ENGINE.available_algorithms() if isinstance(FACE_ENGINE, FaceEngine) else [],
    }


@api_v1.get('/faces/image/{filename:path}')
def api_face_image(filename: str):
    raw_fname = urllib.parse.unquote(filename)
    fname = os.path.basename(raw_fname)
    if not fname or fname in ('.', '..') or fname != raw_fname:
        return JSONResponse({'ok': False, 'error': 'invalid face image path'}, status_code=400)
    fpath = os.path.join(FACES_DIR, fname)
    if os.path.exists(fpath):
        return FileResponse(fpath, media_type='image/png', headers={'Cache-Control': 'no-cache'})
    return JSONResponse({'error': 'not found'}, status_code=404)


@api_v1.post('/faces/config')
def api_faces_config(body: Dict[str, Any]):
    algo_msg = ''
    if 'algorithm' in body and hasattr(FACE_ENGINE, 'set_algorithm'):
        ok_a, msg_a = FACE_ENGINE.set_algorithm(str(body['algorithm']))
        if not ok_a:
            return JSONResponse({'ok': False, 'error': msg_a}, status_code=400)
        algo_msg = msg_a
        ROS_BRIDGE.add_event({'type': 'face', 'level': 'info', 'message': msg_a, 'time': time.strftime('%H:%M:%S')})
    if 'greet_enabled' in body:
        FACE_ENGINE.greet_enabled = bool(body['greet_enabled'])
    if 'tts_enabled' in body:
        FACE_ENGINE.tts_enabled = bool(body['tts_enabled'])
    if 'match_threshold' in body:
        FACE_ENGINE.threshold = float(body['match_threshold'])
    return {
        'ok': True,
        'message': algo_msg or '人脸识别配置已更新',
        'greet_enabled': FACE_ENGINE.greet_enabled,
        'tts_enabled': getattr(FACE_ENGINE, 'tts_enabled', True),
        'threshold': FACE_ENGINE.threshold,
        'backend': getattr(FACE_ENGINE, 'backend', 'haar_hog'),
        'backend_label': getattr(FACE_ENGINE, 'backend_label', 'Haar + CLAHE/HOG'),
    }


@api_v1.post('/faces/enroll')
def api_faces_enroll(body: Dict[str, Any]):
    name = (body.get('name') or '').strip()
    greeting = (body.get('greeting') or '').strip()
    if not name:
        return JSONResponse({'ok': False, 'error': '请输入姓名'}, status_code=400)
    source = body.get('source', 'upload')
    if source == 'camera':
        with ROS_BRIDGE.lock:
            bgr = None if ROS_BRIDGE.latest_raw_bgr is None else ROS_BRIDGE.latest_raw_bgr.copy()
        if bgr is None:
            return JSONResponse({'ok': False, 'error': '当前相机无画面，请先启动导航/相机流'}, status_code=400)
    else:
        b64 = body.get('image_base64', '')
        if ',' in b64:
            b64 = b64.split(',', 1)[1]
        try:
            raw = base64.b64decode(b64)
            arr = np.frombuffer(raw, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        except Exception as e:
            return JSONResponse({'ok': False, 'error': f'图片解码失败: {e}'}, status_code=400)
        if bgr is None:
            return JSONResponse({'ok': False, 'error': '无效图片格式'}, status_code=400)

    res = FACE_ENGINE.enroll(name, greeting, bgr)
    ROS_BRIDGE.add_event({
        'type': 'face', 'level': 'success',
        'message': f'已录入熟人人脸【{name}】({"检测到人脸并自动裁剪" if res["face_detected"] else "已按原图入库"})',
        'time': time.strftime('%H:%M:%S'),
    })
    return {'ok': True, 'enrolled': res, 'faces': FACE_ENGINE.list_faces()}


@api_v1.delete('/faces/{key:path}')
def api_faces_delete(key: str):
    raw_key = urllib.parse.unquote(key)
    safe_key = os.path.basename(raw_key)
    if not safe_key or safe_key in ('.', '..') or safe_key != raw_key:
        return JSONResponse({'ok': False, 'error': 'invalid face key'}, status_code=400)
    ok = FACE_ENGINE.delete(safe_key)
    if ok:
        ROS_BRIDGE.add_event({'type': 'face', 'level': 'info', 'message': f'已从熟人底库移除：{safe_key}', 'time': time.strftime('%H:%M:%S')})
    return {'ok': ok, 'faces': FACE_ENGINE.list_faces()}


@api_v1.get('/camera/snapshot.jpg')
def api_camera_snapshot():
    with ROS_BRIDGE.lock:
        jpg = ROS_BRIDGE.latest_ann_jpg
    return Response(content=jpg or make_placeholder_jpeg(), media_type='image/jpeg', headers={'Cache-Control': 'no-cache'})


@api_v1.get('/gazebo/snapshot.jpg')
def api_gazebo_snapshot():
    gz_path = '/tmp/yardbot_gazebo.jpg'
    if PROC_CTRL.mode == 'sim' and PROC_CTRL.active_stack in ('mapping', 'navigation') and os.path.isfile(gz_path):
        try:
            with open(gz_path, 'rb') as f:
                data = f.read()
            if len(data) > 512:
                return Response(content=data, media_type='image/jpeg', headers={'Cache-Control': 'no-cache'})
        except OSError:
            pass
    hint = 'Gazebo 3D Sim (Start Mapping / Nav2)' if PROC_CTRL.mode == 'sim' else 'Physical Mode (Gazebo Disabled)'
    return Response(content=make_placeholder_jpeg(hint), media_type='image/jpeg', headers={'Cache-Control': 'no-cache'})


@api_v1.get('/stream/camera')
def api_camera_stream():
    placeholder = make_placeholder_jpeg()

    def frame_gen():
        try:
            while True:
                with ROS_BRIDGE.lock:
                    jpg = ROS_BRIDGE.latest_ann_jpg or placeholder
                yield b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n'
                time.sleep(0.16)
        except (GeneratorExit, BrokenPipeError, ConnectionResetError, OSError):
            return
        except Exception:
            return

    return StreamingResponse(
        frame_gen(),
        media_type='multipart/x-mixed-replace; boundary=frame',
        headers={'Cache-Control': 'no-cache'},
    )


@api_v1.get('/stream/gazebo')
def api_gazebo_stream(request: Request, max_frames: int = Query(default=0, ge=0)):
    gz_path = '/tmp/yardbot_gazebo.jpg'
    sim_placeholder = make_placeholder_jpeg('Gazebo 3D Sim (Start Mapping / Nav2)')
    real_placeholder = make_placeholder_jpeg('Physical Mode (Gazebo Disabled)')

    async def frame_gen():
        sent = 0
        try:
            while True:
                if await request.is_disconnected():
                    break
                jpg = None
                is_sim = PROC_CTRL is not None and PROC_CTRL.mode == 'sim'
                if is_sim and os.path.isfile(gz_path):
                    try:
                        with open(gz_path, 'rb') as f:
                            data = f.read()
                        if len(data) > 512:
                            jpg = data
                    except OSError:
                        jpg = None
                if jpg is None:
                    jpg = sim_placeholder if is_sim else real_placeholder
                yield b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n'
                sent += 1
                if max_frames > 0 and sent >= max_frames:
                    break
                await asyncio.sleep(0.4)
        except (asyncio.CancelledError, GeneratorExit, BrokenPipeError, ConnectionResetError, OSError):
            return
        except Exception:
            return

    return StreamingResponse(
        frame_gen(),
        media_type='multipart/x-mixed-replace; boundary=frame',
        headers={'Cache-Control': 'no-cache'},
    )


app.include_router(api_v1)


# ---------------- Single-Port Frontend Proxy / Static SPA ----------------
@app.api_route('/', methods=['GET', 'HEAD'], include_in_schema=False)
def serve_root(request: Request):
    if FRONTEND_DEV_URL:
        return _proxy_to_dev_frontend('', request)
    return _serve_frontend_asset('')


@app.api_route('/{full_path:path}', methods=['GET', 'HEAD'], include_in_schema=False)
def serve_frontend_catchall(full_path: str, request: Request):
    if full_path.startswith('api/'):
        return JSONResponse({'ok': False, 'error': 'API endpoint not found'}, status_code=404)
    if FRONTEND_DEV_URL:
        return _proxy_to_dev_frontend(full_path, request)
    return _serve_frontend_asset(full_path)


def main():
    global FACE_ENGINE, ROS_BRIDGE, PROC_CTRL
    rclpy.init()
    FACE_ENGINE = FaceEngine(FACES_DIR, FACES_META_FILE)
    ROS_BRIDGE = YardBotBridge(FACE_ENGINE)
    PROC_CTRL = ProcessController(ROS_BRIDGE)

    spin_thread = threading.Thread(target=rclpy.spin, args=(ROS_BRIDGE,), daemon=True)
    spin_thread.start()

    scheduler_thread = threading.Thread(target=_patrol_scheduler_loop, daemon=True)
    scheduler_thread.start()

    port = int(os.environ.get('YARDBOT_PORT', '8080'))
    print(f'[YardBot Console] FastAPI listening on http://0.0.0.0:{port} (API: /api/v1/*, Docs: /docs, UI: /#/)', flush=True)

    try:
        uvicorn.run(app, host='0.0.0.0', port=port, log_level='warning')
    finally:
        PROC_CTRL.stop_all(include_hw=True)
        if PROC_CTRL.xvfb_proc is not None and PROC_CTRL.xvfb_proc.poll() is None:
            try:
                PROC_CTRL.xvfb_proc.terminate()
                PROC_CTRL.xvfb_proc.wait(timeout=1.0)
            except Exception:
                pass
        ROS_BRIDGE.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
