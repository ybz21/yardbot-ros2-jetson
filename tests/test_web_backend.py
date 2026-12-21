#!/usr/bin/env python3
"""Unit tests for YardBot FastAPI Web Backend (src/yardbot_web/server.py)."""
import importlib.util
import json
import os
import py_compile
import sys
import tempfile
import threading
import types
import unittest
from unittest import mock

from fastapi.testclient import TestClient


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SERVER_PY = os.path.join(REPO_ROOT, 'src', 'yardbot_web', 'server.py')


def _install_ros2_stubs():
    """Install minimal ROS 2 module stubs so server.py can be imported without ROS 2."""
    saved = {}

    def _reg(name, mod):
        saved[name] = sys.modules.get(name)
        sys.modules[name] = mod

    rclpy_mod = types.ModuleType('rclpy')
    rclpy_mod.init = lambda *a, **kw: None
    rclpy_mod.spin = lambda *a, **kw: None
    rclpy_mod.shutdown = lambda *a, **kw: None
    _reg('rclpy', rclpy_mod)

    action_mod = types.ModuleType('rclpy.action')
    action_mod.ActionClient = type('ActionClient', (), {'__init__': lambda self, *a, **kw: None})
    _reg('rclpy.action', action_mod)

    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = type('Node', (), {'__init__': lambda self, *a, **kw: None})
    _reg('rclpy.node', node_mod)

    qos_mod = types.ModuleType('rclpy.qos')
    qos_mod.QoSProfile = type('QoSProfile', (), {'__init__': lambda self, *a, **kw: None})
    qos_mod.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL=1)
    qos_mod.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2)
    _reg('rclpy.qos', qos_mod)

    cv_bridge_mod = types.ModuleType('cv_bridge')
    cv_bridge_mod.CvBridge = type('CvBridge', (), {})
    _reg('cv_bridge', cv_bridge_mod)

    for pkg, names in (
        ('geometry_msgs.msg', ('PoseStamped', 'PoseWithCovarianceStamped', 'Twist')),
        ('nav_msgs.msg', ('OccupancyGrid', 'Odometry', 'Path')),
        ('nav2_msgs.action', ('ComputePathToPose', 'FollowPath')),
        ('sensor_msgs.msg', ('Image', 'LaserScan', 'Imu')),
        ('std_msgs.msg', ('String',)),
    ):
        root_pkg = pkg.split('.')[0]
        if root_pkg not in sys.modules:
            _reg(root_pkg, types.ModuleType(root_pkg))
        sub = types.ModuleType(pkg)
        for cls_name in names:
            setattr(sub, cls_name, type(cls_name, (), {}))
        _reg(pkg, sub)

    return saved


def _restore_modules(saved):
    for name, prev in saved.items():
        if prev is None:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = prev


def _load_server_module(ws_dir: str):
    saved_mods = _install_ros2_stubs()
    prev_ws = os.environ.get('YARDBOT_WS_DIR')
    os.environ['YARDBOT_WS_DIR'] = ws_dir
    try:
        spec = importlib.util.spec_from_file_location('yardbot_server_under_test', SERVER_PY)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        if prev_ws is None:
            os.environ.pop('YARDBOT_WS_DIR', None)
        else:
            os.environ['YARDBOT_WS_DIR'] = prev_ws
        _restore_modules(saved_mods)


class _DummyProc:
    def __init__(self, pid=99999):
        self.pid = pid
        self.terminated = False

    def poll(self):
        return 0 if self.terminated else None

    def wait(self, timeout=None):
        self.terminated = True
        return 0


class _DummyBridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.events = []
        self.patrol_running = False
        self.patrol_status = '空闲'
        self.current_wp_idx = -1
        self.robot_pose = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        self.cats = {}
        self.scan_points = []
        self.global_plan = []
        self.trail = []
        self.live_map_png = None
        self.live_map_meta = None
        self.map_stats = {}
        self.latest_ann_jpg = None

    def add_event(self, evt):
        self.events.append(evt)

    def stop_patrol(self):
        self.patrol_running = False

    def probe_sensors(self, mode):
        return []


class TestWebBackendStaticChecks(unittest.TestCase):
    def test_server_py_compile(self):
        compiled = py_compile.compile(SERVER_PY, doraise=True)
        self.assertTrue(os.path.exists(compiled))

    def test_fastapi_v1_routes_and_symbols_present(self):
        with open(SERVER_PY, 'r', encoding='utf-8') as f:
            src = f.read()
        for token in (
            'FastAPI(',
            "APIRouter(prefix='/api/v1'",
            'HW_CONFIG_FILE',
            '/hardware/config',
            '/hardware/logs/',
            '/hardware/bringup_all',
            '/hardware/stop_all',
            '/hardware/diff/baseline',
            '/hardware/diff/compare',
            '/hardware/ai_prompt',
            'def stop_all_hw(',
            'def bringup_all_hw(',
            'os.path.basename',
        ):
            self.assertIn(token, src, f'Missing required symbol/route in server.py: {token}')


class TestHardwareConfigAndLogs(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.srv = _load_server_module(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_hw_config_default_and_roundtrip(self):
        cfg_file = os.path.join(self.tmp.name, 'hardware_config.json')
        default_cfg = self.srv.load_hw_config(cfg_file)
        self.assertEqual(default_cfg['camera']['device'], '/dev/video0')
        self.assertEqual(default_cfg['lidar']['brand'], 'rplidar')
        self.assertEqual(default_cfg['chassis']['protocol'], 'uart')

        saved = self.srv.save_hw_config(
            {'camera': {'device': '/dev/video2', 'width': 1280, 'height': 720}},
            config_file=cfg_file,
        )
        self.assertTrue(os.path.exists(cfg_file))
        self.assertEqual(saved['camera']['device'], '/dev/video2')
        reloaded = self.srv.load_hw_config(cfg_file)
        self.assertEqual(reloaded['camera']['width'], 1280)

    def test_hw_config_corrupted_json_fallback(self):
        cfg_file = os.path.join(self.tmp.name, 'hardware_config.json')
        with open(cfg_file, 'w', encoding='utf-8') as f:
            f.write('{broken json')
        cfg = self.srv.load_hw_config(cfg_file)
        self.assertEqual(cfg['lidar']['baudrate'], 115200)

    def test_log_path_validation(self):
        self.assertEqual(self.srv.get_log_path('camera'), '/tmp/yardbot_hw_camera.log')
        self.assertEqual(self.srv.get_log_path('stack'), '/tmp/yardbot_stack.log')
        self.assertIsNone(self.srv.get_log_path('../etc/passwd'))
        self.assertIsNone(self.srv.get_log_path('unknown'))

    def test_read_tail_lines(self):
        self.assertEqual(self.srv.read_tail_lines('/tmp/nonexistent_yardbot_log_99999.log'), [])
        p = os.path.join(self.tmp.name, 'sample.log')
        with open(p, 'w', encoding='utf-8') as f:
            for i in range(120):
                f.write(f'line-{i}\n')
        tail = self.srv.read_tail_lines(p, max_lines=80)
        self.assertEqual(len(tail), 80)
        self.assertEqual(tail[0], 'line-40')
        self.assertEqual(tail[-1], 'line-119')


class TestFastAPIEndpointsAndLifecycle(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.srv = _load_server_module(self.tmp.name)
        self.bridge = _DummyBridge()
        self.srv.ROS_BRIDGE = self.bridge
        self.srv.FACE_ENGINE = mock.MagicMock()
        self.srv.FACE_ENGINE.greet_enabled = True
        self.srv.FACE_ENGINE.threshold = 0.70
        self.srv.FACE_ENGINE.list_faces.return_value = []
        self.srv.PROC_CTRL = self.srv.ProcessController(self.bridge)
        self.client = TestClient(self.srv.app, raise_server_exceptions=False)

    def tearDown(self):
        self.tmp.cleanup()

    def test_health_docs_and_single_port_spa_root(self):
        r = self.client.get('/api/v1/health')
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()['ok'])
        self.assertEqual(r.json()['api_version'], 'v1')

        r_head = self.client.head('/')
        self.assertEqual(r_head.status_code, 200)

        r_root = self.client.get('/')
        self.assertEqual(r_root.status_code, 200)
        self.assertIn('<div id="root"></div>', r_root.text)

        r_docs = self.client.get('/openapi.json')
        self.assertEqual(r_docs.status_code, 200)
        self.assertIn('/api/v1/state', r_docs.json()['paths'])

    def test_hardware_config_diff_and_ai_prompt(self):
        r = self.client.get('/api/v1/hardware/config')
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.json()['config']['camera']['device'], '/dev/video0')

        r = self.client.post('/api/v1/hardware/config', json={'lidar': {'brand': 'ydlidar', 'port': '/dev/ttyUSB3', 'baudrate': 256000}})
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.json()['config']['lidar']['brand'], 'ydlidar')

        r = self.client.post('/api/v1/hardware/diff/baseline', json={})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()['ok'])

        r = self.client.post('/api/v1/hardware/diff/compare', json={})
        self.assertEqual(r.status_code, 200)
        self.assertIn('diff', r.json())

        r = self.client.get('/api/v1/hardware/ai_prompt?goal=test')
        self.assertEqual(r.status_code, 200)
        self.assertIn('src/hardware_drivers/lidar_driver.py', r.json()['prompt'])

    def test_hardware_logs_and_path_traversal_protection(self):
        r = self.client.get('/api/v1/hardware/logs/camera?lines=5')
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()['ok'])

        r = self.client.get('/api/v1/hardware/logs/invalid_target')
        self.assertEqual(r.status_code, 400)

        r = self.client.get('/api/v1/faces/image/..%2F..%2Fetc%2Fpasswd')
        self.assertEqual(r.status_code, 400)

        r = self.client.get('/api/v1/maps/..%2F..%2Fetc%2Fpasswd.png')
        self.assertEqual(r.status_code, 400)

    def test_bringup_and_stop_all_hw(self):
        spawned = []

        def fake_popen(*args, **kwargs):
            p = _DummyProc(pid=50000 + len(spawned))
            spawned.append(p)
            return p

        with mock.patch.object(self.srv.subprocess, 'Popen', side_effect=fake_popen), \
             mock.patch.object(self.srv.os, 'killpg', return_value=None), \
             mock.patch.object(self.srv.os, 'getpgid', return_value=50000):
            r = self.client.post('/api/v1/hardware/bringup_all', json={'targets': ['camera', 'lidar', 'chassis']})
            self.assertEqual(r.status_code, 200)
            self.assertTrue(r.json()['ok'])
            self.assertEqual(r.json()['running'], {'camera': True, 'lidar': True, 'chassis': True})

            r = self.client.post('/api/v1/hardware/stop_all', json={})
            self.assertEqual(r.status_code, 200)
            self.assertEqual(r.json()['running'], {'camera': False, 'lidar': False, 'chassis': False})

    def test_unhandled_exception_returns_json_500(self):
        with mock.patch.object(self.srv, 'list_saved_maps', side_effect=RuntimeError('boom')):
            r = self.client.get('/api/v1/maps')
            self.assertEqual(r.status_code, 500)
            self.assertFalse(r.json()['ok'])
            self.assertIn('boom', r.json()['error'])

    def test_yunet_sface_deep_face_engine(self):
        laowang = os.path.join(REPO_ROOT, 'assets', 'faces', 'laowang.png')
        stranger = os.path.join(REPO_ROOT, 'assets', 'faces', 'stranger.png')
        if not (os.path.isfile(laowang) and os.path.isfile(stranger)):
            self.skipTest('face portraits missing')
        if not hasattr(self.srv.cv2, 'FaceDetectorYN'):
            self.skipTest('real cv2 not loaded in this test runner process')
        fdir = os.path.join(self.tmp.name, 'faces_test')
        os.makedirs(fdir, exist_ok=True)
        fe = self.srv.FaceEngine(fdir, os.path.join(fdir, 'meta.json'))
        self.assertEqual(fe.backend, 'yunet_sface')
        img_lw = self.srv.cv2.imread(laowang)
        img_st = self.srv.cv2.imread(stranger)
        fe.enroll('老王', '你好老王', img_lw)
        events = []
        fe.process_frame(img_lw, event_cb=events.append)
        self.assertTrue(any(e['type'] == 'familiar_greeting' for e in events))
        events.clear()
        fe.process_frame(img_st, event_cb=events.append)
        self.assertTrue(any(e['type'] == 'stranger_detected' for e in events))


if __name__ == '__main__':
    unittest.main()
