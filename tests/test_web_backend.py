#!/usr/bin/env python3
"""Unit tests for YardBot FastAPI Web Backend (src/yardbot_web/server.py)."""
import importlib.util
import io
import json
import os
import py_compile
import sys
import tempfile
import threading
import time
import types
import unittest
import zipfile
from unittest import mock

from fastapi.testclient import TestClient
import numpy as np
from PIL import Image as PILImage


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
        self.started_patrols = []

    def add_event(self, evt):
        self.events.append(evt)

    def start_patrol_thread(self, waypoints, loop_patrol=False):
        if self.patrol_running or not waypoints:
            return False, 'cannot start'
        self.patrol_running = True
        self.started_patrols.append((list(waypoints), bool(loop_patrol)))
        return True, 'started'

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
            '/hardware/verify',
            'EVENT_SNAP_DIR',
            'EVENT_SNAP_META',
            'def save_event_snapshot(',
            '/events/snapshots',
            '/maps/{map_name:path}/export',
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
        self.srv.FACE_ENGINE.tts_enabled = True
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
        self.assertEqual(fe.backend, 'yunet_arcface')
        img_lw = self.srv.cv2.imread(laowang)
        img_st = self.srv.cv2.imread(stranger)
        fe.enroll('老王', '你好老王', img_lw)

        for algo in ('yunet_arcface', 'yunet_sface', 'yunet_sface_l2', 'haar_hog'):
            ok, _ = fe.set_algorithm(algo)
            self.assertTrue(ok, f'Failed to switch to {algo}')
            fe.last_greet_ts.clear()
            events = []
            fe.process_frame(img_lw, event_cb=events.append)
            self.assertTrue(any(e['type'] == 'familiar_greeting' for e in events), f'{algo} failed familiar_greeting')
            if algo != 'haar_hog':
                events.clear()
                fe.process_frame(img_st, event_cb=events.append)
                self.assertTrue(any(e['type'] == 'stranger_detected' for e in events), f'{algo} failed stranger_detected')

    def test_system_checkup_endpoint(self):
        fake_sniff = {
            'summary': {'permission_issues': ['/dev/ttyUSB0']},
            'cameras': [],
            'lidars': [],
            'chassis': [],
        }
        with mock.patch.object(self.srv.hardware_sniffer, 'sniff_all', return_value=fake_sniff):
            r = self.client.get('/api/v1/system/checkup')
        self.assertEqual(r.status_code, 200)
        data = r.json()
        self.assertTrue(data['ok'])
        self.assertIn(data['overall'], ('ok', 'warn', 'error'))
        self.assertTrue(data['timestamp'])
        checks = data['checks']
        self.assertGreaterEqual(len(checks), 7)
        ids = {c['id'] for c in checks}
        for expected_id in ('ros2_foxy', 'rmw_cyclonedds', 'face_models', 'hardware_permissions', 'memory', 'disk', 'cpu_thermal'):
            self.assertIn(expected_id, ids)
        for c in checks:
            for key in ('id', 'name', 'status', 'detail', 'fix_hint'):
                self.assertIn(key, c)
            self.assertIn(c['status'], ('ok', 'warn', 'error'))
        perm_check = next(c for c in checks if c['id'] == 'hardware_permissions')
        self.assertEqual(perm_check['status'], 'warn')
        self.assertIn('/dev/ttyUSB0', perm_check['detail'])

    def test_tts_test_and_faces_tts_config(self):
        # Case 1: espeak-ng available
        dummy_proc = _DummyProc(pid=60001)
        with mock.patch.object(self.srv.shutil, 'which', side_effect=lambda c: '/usr/bin/espeak-ng' if c == 'espeak-ng' else None), \
             mock.patch.object(self.srv.subprocess, 'Popen', return_value=dummy_proc) as mock_popen:
            r = self.client.post('/api/v1/tts/test', json={'text': '你好，欢迎回家'})
            self.assertEqual(r.status_code, 200)
            self.assertTrue(r.json()['ok'])
            self.assertEqual(r.json()['engine'], 'espeak-ng')
            mock_popen.assert_called_once()

        # Case 2: no TTS binary installed -> silently skips without error
        with mock.patch.object(self.srv.shutil, 'which', return_value=None):
            r = self.client.post('/api/v1/tts/test', json={'text': '测试静默跳过'})
            self.assertEqual(r.status_code, 200)
            self.assertTrue(r.json()['ok'])
            self.assertIsNone(r.json()['engine'])

        # Case 3: faces/config, faces, and state reflect tts_enabled
        r_cfg = self.client.post('/api/v1/faces/config', json={'tts_enabled': False, 'greet_enabled': True})
        self.assertEqual(r_cfg.status_code, 200)
        self.assertFalse(r_cfg.json()['tts_enabled'])
        self.assertFalse(self.client.get('/api/v1/faces').json()['tts_enabled'])
        self.assertFalse(self.client.get('/api/v1/state').json()['tts_enabled'])

    def test_alerts_config_webhook_and_scheduler(self):
        r = self.client.get('/api/v1/alerts/config')
        self.assertEqual(r.status_code, 200)
        self.assertFalse(r.json()['config']['webhook_enabled'])
        self.assertEqual(r.json()['config']['schedule_interval_min'], 30)

        wps = [{'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'name': '门口'}]
        r = self.client.post('/api/v1/alerts/config', json={
            'webhook_enabled': True,
            'webhook_url': 'http://127.0.0.1:9999/webhook',
            'schedule_enabled': True,
            'schedule_interval_min': 15,
            'schedule_waypoints': wps,
        })
        self.assertEqual(r.status_code, 200)
        saved = r.json()['config']
        self.assertTrue(saved['webhook_enabled'])
        self.assertEqual(saved['webhook_url'], 'http://127.0.0.1:9999/webhook')
        self.assertTrue(saved['schedule_enabled'])
        self.assertEqual(saved['schedule_interval_min'], 15)
        self.assertEqual(saved['schedule_waypoints'], wps)
        self.assertTrue(os.path.exists(self.srv.ALERTS_CONFIG_FILE))

        # Stranger webhook async POST (mocked urlopen so no network call occurs)
        posted = []
        done_evt = threading.Event()

        def fake_urlopen(req, timeout=3):
            posted.append((req.full_url, json.loads(req.data.decode('utf-8')), timeout))
            done_evt.set()
            cm = mock.MagicMock()
            cm.__enter__.return_value = cm
            cm.__exit__.return_value = False
            return cm

        with mock.patch.object(self.srv.urllib.request, 'urlopen', side_effect=fake_urlopen):
            dispatched = self.srv.send_stranger_webhook_async({'type': 'stranger_detected', 'message': '陌生人靠近', 'time': '12:00:00'})
            self.assertTrue(dispatched)
            self.assertTrue(done_evt.wait(timeout=2.0))
        self.assertEqual(len(posted), 1)
        self.assertEqual(posted[0][0], 'http://127.0.0.1:9999/webhook')
        self.assertEqual(posted[0][1]['msgtype'], 'text')
        self.assertIn('陌生人靠近', posted[0][1]['text']['content'])
        self.assertEqual(posted[0][2], 3)

        # Scheduled patrol tick triggers patrol when enabled & idle, and skips while running
        self.srv._LAST_SCHEDULED_PATROL_TS = 0.0
        self.assertTrue(self.srv._run_scheduled_patrol_tick(now=1000.0))
        self.assertEqual(len(self.bridge.started_patrols), 1)
        self.assertFalse(self.srv._run_scheduled_patrol_tick(now=1010.0))
        self.bridge.patrol_running = False
        self.assertFalse(self.srv._run_scheduled_patrol_tick(now=1100.0))  # < 15 min interval
        self.assertTrue(self.srv._run_scheduled_patrol_tick(now=1000.0 + 15 * 60 + 1))
        self.assertEqual(len(self.bridge.started_patrols), 2)

    def test_stream_gazebo_mjpeg(self):
        # Sim mode without /tmp/yardbot_gazebo.jpg -> returns placeholder MJPEG frame
        r = self.client.get('/api/v1/stream/gazebo?max_frames=1')
        self.assertEqual(r.status_code, 200)
        self.assertIn('multipart/x-mixed-replace', r.headers.get('content-type', ''))
        self.assertIn('boundary=frame', r.headers.get('content-type', ''))
        self.assertIn(b'--frame\r\n', r.content)
        self.assertIn(b'Content-Type: image/jpeg', r.content)

        # Physical mode -> also returns placeholder MJPEG frame cleanly
        self.srv.PROC_CTRL.mode = 'real'
        r2 = self.client.get('/api/v1/stream/gazebo?max_frames=1')
        self.assertEqual(r2.status_code, 200)
        self.assertIn(b'--frame\r\n', r2.content)
        self.srv.PROC_CTRL.mode = 'sim'

    def test_ws_state_pushes_identical_payload(self):
        http_state = self.client.get('/api/v1/state').json()
        with self.client.websocket_connect('/api/v1/ws/state') as ws:
            ws_state = ws.receive_json()
        self.assertEqual(set(ws_state.keys()), set(http_state.keys()))
        self.assertEqual(ws_state['mode'], http_state['mode'])
        self.assertEqual(ws_state['active_stack'], http_state['active_stack'])
        self.assertEqual(ws_state['tts_enabled'], http_state['tts_enabled'])
        self.assertEqual(ws_state['robot_pose'], http_state['robot_pose'])

    def test_event_snapshots_album_ring_buffer_and_path_traversal(self):
        # Initially empty
        r = self.client.get('/api/v1/events/snapshots')
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()['ok'])
        self.assertEqual(r.json()['snapshots'], [])

        # Save 32 snapshots (mix of BGR ndarray and raw JPEG bytes) -> ring buffer keeps latest 30
        bgr = np.zeros((48, 64, 3), dtype=np.uint8)
        jpg_bytes = self.srv.make_placeholder_jpeg('snap')
        created_files = []
        for i in range(32):
            evt = {
                'type': 'familiar_greeting' if i % 2 == 0 else 'stranger_detected',
                'level': 'success' if i % 2 == 0 else 'warn',
                'name': '老王' if i % 2 == 0 else '',
                'similarity': 0.88 if i % 2 == 0 else 0.12,
                'message': f'evt-{i}',
                'time': '12:00:00',
            }
            rec = self.srv.save_event_snapshot(evt, bgr if i % 2 == 0 else jpg_bytes)
            self.assertIsNotNone(rec)
            created_files.append(rec['file'])

        r = self.client.get('/api/v1/events/snapshots')
        self.assertEqual(r.status_code, 200)
        snaps = r.json()['snapshots']
        self.assertEqual(len(snaps), 30)
        self.assertEqual(snaps[0]['message'], 'evt-31')
        self.assertEqual(snaps[-1]['message'], 'evt-2')
        for field in ('id', 'type', 'level', 'name', 'similarity', 'message', 'time', 'file', 'image_url'):
            self.assertIn(field, snaps[0])
        self.assertEqual(snaps[0]['image_url'], f"/api/v1/events/snapshots/{snaps[0]['file']}")

        # Oldest 2 files were evicted from disk
        self.assertFalse(os.path.exists(os.path.join(self.srv.EVENT_SNAP_DIR, created_files[0])))
        self.assertFalse(os.path.exists(os.path.join(self.srv.EVENT_SNAP_DIR, created_files[1])))
        self.assertTrue(os.path.isfile(os.path.join(self.srv.EVENT_SNAP_DIR, created_files[-1])))

        # Fetch valid JPEG snapshot
        r_img = self.client.get(snaps[0]['image_url'])
        self.assertEqual(r_img.status_code, 200)
        self.assertIn('image/jpeg', r_img.headers.get('content-type', ''))
        self.assertGreater(len(r_img.content), 20)

        # Missing snapshot -> 404
        r_404 = self.client.get('/api/v1/events/snapshots/does_not_exist.jpg')
        self.assertEqual(r_404.status_code, 404)

        # Path traversal -> 400
        for bad in ('..%2F..%2Fetc%2Fpasswd', 'sub%2Ffile.jpg', '..%5Csecret.jpg'):
            r_bad = self.client.get(f'/api/v1/events/snapshots/{bad}')
            self.assertEqual(r_bad.status_code, 400, f'Expected 400 for {bad}')

        # Clear snapshots via DELETE
        r_del = self.client.delete('/api/v1/events/snapshots')
        self.assertEqual(r_del.status_code, 200)
        self.assertEqual(r_del.json(), {'ok': True, 'snapshots': []})
        self.assertFalse(os.path.exists(os.path.join(self.srv.EVENT_SNAP_DIR, created_files[-1])))

    def _create_dummy_map(self, name: str):
        pgm_path = os.path.join(self.srv.MAPS_DIR, f'{name}.pgm')
        yaml_path = os.path.join(self.srv.MAPS_DIR, f'{name}.yaml')
        png_path = os.path.join(self.srv.MAPS_DIR, f'{name}.png')
        PILImage.new('L', (16, 16), 254).save(pgm_path)
        PILImage.new('RGB', (16, 16), (242, 245, 248)).save(png_path)
        with open(yaml_path, 'w', encoding='utf-8') as f:
            f.write(f'image: {name}.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n')
        return pgm_path, yaml_path, png_path

    def test_map_zip_export_and_safe_delete(self):
        pgm_path, yaml_path, png_path = self._create_dummy_map('yard_test_map')

        # Export ZIP
        r_zip = self.client.get('/api/v1/maps/yard_test_map/export')
        self.assertEqual(r_zip.status_code, 200)
        self.assertEqual(r_zip.headers.get('content-type'), 'application/zip')
        self.assertIn('attachment; filename="yard_test_map.zip"', r_zip.headers.get('content-disposition', ''))
        with zipfile.ZipFile(io.BytesIO(r_zip.content), 'r') as zf:
            names = set(zf.namelist())
            self.assertEqual(names, {'yard_test_map.pgm', 'yard_test_map.yaml', 'yard_test_map.png'})
            self.assertGreater(len(zf.read('yard_test_map.png')), 20)

        # Export missing map -> 404; path traversal -> 400
        self.assertEqual(self.client.get('/api/v1/maps/nonexistent_map/export').status_code, 404)
        self.assertEqual(self.client.get('/api/v1/maps/..%2F..%2Fetc%2Fpasswd/export').status_code, 400)

        # Delete blocked while navigating with active map -> 400
        self.srv.PROC_CTRL.active_stack = 'navigation'
        self.srv.PROC_CTRL.active_map = 'yard_test_map'
        r_blocked = self.client.delete('/api/v1/maps/yard_test_map')
        self.assertEqual(r_blocked.status_code, 400)
        self.assertFalse(r_blocked.json()['ok'])
        self.assertTrue(os.path.isfile(yaml_path))

        # Delete path traversal -> 400; missing -> 404
        self.assertEqual(self.client.delete('/api/v1/maps/..%2F..%2Fetc%2Fpasswd').status_code, 400)
        self.assertEqual(self.client.delete('/api/v1/maps/no_such_map').status_code, 404)

        # Stop navigation -> delete succeeds and cleans .pgm/.yaml/.png
        self.srv.PROC_CTRL.active_stack = 'idle'
        r_del = self.client.delete('/api/v1/maps/yard_test_map')
        self.assertEqual(r_del.status_code, 200)
        self.assertTrue(r_del.json()['ok'])
        self.assertEqual([m['name'] for m in r_del.json()['maps']], [])
        self.assertFalse(os.path.exists(pgm_path))
        self.assertFalse(os.path.exists(yaml_path))
        self.assertFalse(os.path.exists(png_path))

    def test_hardware_verify_endpoint(self):
        # Case 1: nothing online
        r0 = self.client.get('/api/v1/hardware/verify')
        self.assertEqual(r0.status_code, 200)
        d0 = r0.json()
        self.assertTrue(d0['ok'])
        self.assertEqual(d0['mode'], 'sim')
        self.assertFalse(d0['ready_for_mapping'])
        self.assertFalse(d0['ready_for_navigation'])
        self.assertIsInstance(d0['summary'], str)
        self.assertTrue(d0['summary'])
        ids = {item['id'] for item in d0['items']}
        self.assertEqual(ids, {'scan', 'odom', 'camera', 'nav2', 'drivers'})
        for item in d0['items']:
            for k in ('id', 'name', 'ok', 'detail', 'action_hint'):
                self.assertIn(k, item)
            self.assertFalse(item['ok'])

        # Case 2: scan + odom online -> ready_for_mapping True, ready_for_navigation False
        now = time.time()
        self.bridge.ts_scan = [now - 0.2, now - 0.1, now]
        self.bridge.ts_odom = [now - 0.2, now - 0.1, now]
        self.bridge.ts_cam = []
        self.bridge.scan_beams = 360
        self.bridge._hz = lambda dq: 10.0 if len(dq) >= 2 else 0.0
        self.bridge.plan_client = mock.MagicMock()
        self.bridge.plan_client.server_is_ready.return_value = False
        self.bridge.follow_client = mock.MagicMock()
        self.bridge.follow_client.server_is_ready.return_value = False

        r1 = self.client.get('/api/v1/hardware/verify')
        self.assertEqual(r1.status_code, 200)
        d1 = r1.json()
        self.assertTrue(d1['ready_for_mapping'])
        self.assertFalse(d1['ready_for_navigation'])

        # Case 3: Nav2 ready + camera + all 3 drivers running in real mode
        self.srv.PROC_CTRL.mode = 'real'
        self.bridge.ts_cam = [now - 0.2, now - 0.1, now]
        self.bridge.cam_res = '640x480'
        self.bridge.plan_client.server_is_ready.return_value = True
        self.bridge.follow_client.server_is_ready.return_value = True
        self.srv.PROC_CTRL.hw_procs = {
            'camera': _DummyProc(pid=70001),
            'lidar': _DummyProc(pid=70002),
            'chassis': _DummyProc(pid=70003),
        }
        r2 = self.client.get('/api/v1/hardware/verify')
        self.assertEqual(r2.status_code, 200)
        d2 = r2.json()
        self.assertEqual(d2['mode'], 'real')
        self.assertTrue(d2['ready_for_mapping'])
        self.assertTrue(d2['ready_for_navigation'])
        self.assertTrue(all(item['ok'] for item in d2['items']))


if __name__ == '__main__':
    unittest.main()
