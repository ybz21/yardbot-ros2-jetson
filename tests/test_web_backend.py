#!/usr/bin/env python3
"""Unit tests for YardBot Web Backend (src/yardbot_web/server.py)."""
import http.client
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
    """Load src/yardbot_web/server.py in isolation with YARDBOT_WS_DIR pointed to ws_dir."""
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
    """Fake Popen process for testing ProcessController without spawning real ROS nodes."""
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

    def test_required_routes_and_symbols_present(self):
        with open(SERVER_PY, 'r', encoding='utf-8') as f:
            src = f.read()
        required_tokens = [
            'HW_CONFIG_FILE',
            '/api/hardware/config',
            '/api/hardware/logs/',
            '/api/hardware/bringup_all',
            '/api/hardware/stop_all',
            'def do_HEAD(',
            'def stop_all_hw(',
            'def bringup_all_hw(',
            'os.path.basename',
        ]
        for token in required_tokens:
            self.assertIn(token, src, f'Missing required symbol/route in server.py: {token}')


class TestHardwareConfigAndLogs(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.srv = _load_server_module(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_hw_config_default_and_roundtrip(self):
        cfg_file = os.path.join(self.tmp.name, 'hardware_config.json')
        self.assertFalse(os.path.exists(cfg_file))

        # Missing file returns defaults
        default_cfg = self.srv.load_hw_config(cfg_file)
        self.assertEqual(default_cfg['camera']['device'], '/dev/video0')
        self.assertEqual(default_cfg['lidar']['baudrate'], 115200)
        self.assertEqual(default_cfg['chassis']['protocol'], 'uart')

        # Save partial config updates only specified target
        saved = self.srv.save_hw_config({
            'camera': {'device': '/dev/video2', 'fps': 30, 'enabled': True},
            'lidar': {'brand': 'ydlidar', 'port': '/dev/ydlidar', 'baudrate': 256000, 'enabled': False},
        }, config_file=cfg_file)
        self.assertTrue(os.path.exists(cfg_file))
        self.assertEqual(saved['camera']['device'], '/dev/video2')
        self.assertEqual(saved['camera']['fps'], 30)
        self.assertEqual(saved['lidar']['brand'], 'ydlidar')
        self.assertFalse(saved['lidar']['enabled'])
        self.assertEqual(saved['chassis']['port'], '/dev/ttyTHS0')

        # Update single target strips transient 'target' key
        updated = self.srv.update_hw_target_config(
            'chassis',
            {'target': 'chassis', 'protocol': 'can', 'port': 'can0', 'baudrate': 500000},
            config_file=cfg_file,
        )
        self.assertNotIn('target', updated['chassis'])
        self.assertEqual(updated['chassis']['protocol'], 'can')
        self.assertEqual(updated['camera']['device'], '/dev/video2')

        # Reload from disk
        reloaded = self.srv.load_hw_config(cfg_file)
        self.assertEqual(reloaded['chassis']['port'], 'can0')
        self.assertEqual(reloaded['lidar']['baudrate'], 256000)

    def test_hw_config_corrupted_json_fallback(self):
        cfg_file = os.path.join(self.tmp.name, 'corrupt.json')
        with open(cfg_file, 'w', encoding='utf-8') as f:
            f.write('{not valid json')
        cfg = self.srv.load_hw_config(cfg_file)
        self.assertEqual(cfg['camera']['device'], '/dev/video0')

    def test_log_path_validation(self):
        self.assertEqual(self.srv.get_log_path('camera'), '/tmp/yardbot_hw_camera.log')
        self.assertEqual(self.srv.get_log_path('lidar'), '/tmp/yardbot_hw_lidar.log')
        self.assertEqual(self.srv.get_log_path('chassis'), '/tmp/yardbot_hw_chassis.log')
        self.assertEqual(self.srv.get_log_path('stack'), '/tmp/yardbot_stack.log')
        self.assertIsNone(self.srv.get_log_path('../etc/passwd'))
        self.assertIsNone(self.srv.get_log_path('foo/camera'))
        self.assertIsNone(self.srv.get_log_path('unknown'))

    def test_read_tail_lines(self):
        missing = os.path.join(self.tmp.name, 'does_not_exist.log')
        self.assertEqual(self.srv.read_tail_lines(missing, 80), [])

        log_file = os.path.join(self.tmp.name, 'sample.log')
        with open(log_file, 'w', encoding='utf-8') as f:
            for i in range(1, 121):
                f.write(f'line-{i}\n')

        tail80 = self.srv.read_tail_lines(log_file, 80)
        self.assertEqual(len(tail80), 80)
        self.assertEqual(tail80[0], 'line-41')
        self.assertEqual(tail80[-1], 'line-120')

        tail5 = self.srv.read_tail_lines(log_file, 5)
        self.assertEqual(tail5, ['line-116', 'line-117', 'line-118', 'line-119', 'line-120'])


class TestWebBackendHTTPAndLifecycle(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.srv = _load_server_module(self.tmp.name)
        self.bridge = _DummyBridge()
        self.ctrl = self.srv.ProcessController(self.bridge)
        self.srv.ROS_BRIDGE = self.bridge
        self.srv.PROC_CTRL = self.ctrl
        self.srv.FACE_ENGINE = types.SimpleNamespace(
            greet_enabled=True, threshold=0.70, list_faces=lambda: [], delete=lambda k: False
        )
        self.httpd = self.srv.YardBotHTTPServer(('127.0.0.1', 0), self.srv.YardBotHTTPHandler)
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.tmp.cleanup()

    def _req(self, method, path, body=None):
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5)
        headers = {}
        payload = None
        if body is not None:
            payload = json.dumps(body).encode('utf-8')
            headers['Content-Type'] = 'application/json'
            headers['Content-Length'] = str(len(payload))
        conn.request(method, path, body=payload, headers=headers)
        resp = conn.getresponse()
        raw = resp.read()
        conn.close()
        return resp.status, raw

    def test_head_returns_200(self):
        status, body = self._req('HEAD', '/')
        self.assertEqual(status, 200)
        self.assertEqual(body, b'')

        status2, _ = self._req('HEAD', '/api/hardware/config')
        self.assertEqual(status2, 200)

    def test_hardware_config_endpoints(self):
        st, raw = self._req('GET', '/api/hardware/config')
        self.assertEqual(st, 200)
        data = json.loads(raw)
        self.assertTrue(data['ok'])
        self.assertIn('camera', data['config'])

        st, raw = self._req('POST', '/api/hardware/config', {
            'camera': {'device': '/dev/video4', 'width': 1280, 'height': 720, 'fps': 20, 'enabled': True},
            'lidar': {'enabled': False},
        })
        self.assertEqual(st, 200)
        data = json.loads(raw)
        self.assertTrue(data['ok'])
        self.assertEqual(data['config']['camera']['device'], '/dev/video4')
        self.assertFalse(data['config']['lidar']['enabled'])

        st, raw = self._req('GET', '/api/hardware/config')
        self.assertEqual(st, 200)
        self.assertEqual(json.loads(raw)['config']['camera']['width'], 1280)

    def test_start_hw_persists_config_and_bringup_stop_all(self):
        spawned = []

        def fake_popen(*args, **kwargs):
            p = _DummyProc(pid=10000 + len(spawned))
            spawned.append(p)
            return p

        def fake_terminate(p, wait_sec=0.5):
            p.terminated = True

        with mock.patch.object(self.srv.subprocess, 'Popen', side_effect=fake_popen), \
             mock.patch.object(self.ctrl, '_terminate_proc', side_effect=fake_terminate), \
             mock.patch.object(self.srv.subprocess, 'run'):
            # Start camera -> auto-persists camera config
            st, raw = self._req('POST', '/api/hardware/start', {
                'target': 'camera', 'device': '/dev/video9', 'width': 800, 'height': 600, 'fps': 24
            })
            self.assertEqual(st, 200)
            res = json.loads(raw)
            self.assertTrue(res['ok'])
            self.assertTrue(res['running']['camera'])

            persisted = self.srv.load_hw_config()
            self.assertEqual(persisted['camera']['device'], '/dev/video9')
            self.assertEqual(persisted['camera']['fps'], 24)

            # Disable lidar in config, then bringup_all should start camera & chassis only
            self.srv.save_hw_config({'lidar': {'enabled': False}})
            st, raw = self._req('POST', '/api/hardware/bringup_all', {})
            self.assertEqual(st, 200)
            res = json.loads(raw)
            self.assertTrue(res['ok'])
            self.assertIn('camera', res['results'])
            self.assertIn('chassis', res['results'])
            self.assertNotIn('lidar', res['results'])
            self.assertTrue(res['running']['camera'])
            self.assertTrue(res['running']['chassis'])
            self.assertFalse(res['running']['lidar'])

            # stop_all stops all hardware drivers
            st, raw = self._req('POST', '/api/hardware/stop_all', {})
            self.assertEqual(st, 200)
            res = json.loads(raw)
            self.assertTrue(res['ok'])
            self.assertFalse(any(res['running'].values()))

            # ProcessController.stop_all() also cleans hw_procs
            self._req('POST', '/api/hardware/start', {'target': 'lidar', 'port': '/dev/rplidar'})
            self.assertTrue(self.ctrl.hw_status()['lidar'])
            self.ctrl.stop_all()
            self.assertEqual(self.ctrl.hw_procs, {})
            self.assertFalse(self.ctrl.hw_status()['lidar'])

    def test_hardware_logs_endpoint(self):
        fake_log = os.path.join(self.tmp.name, 'yardbot_hw_camera.log')
        with mock.patch.object(self.srv, 'get_log_path', side_effect=lambda t: fake_log if t == 'camera' else None):
            # Missing log file -> 200 with empty list (not 500)
            st, raw = self._req('GET', '/api/hardware/logs/camera')
            self.assertEqual(st, 200)
            data = json.loads(raw)
            self.assertTrue(data['ok'])
            self.assertEqual(data['target'], 'camera')
            self.assertEqual(data['lines'], [])

            # Existing log file -> returns last 80 lines
            with open(fake_log, 'w', encoding='utf-8') as f:
                for i in range(100):
                    f.write(f'cam-log-{i}\n')
            st, raw = self._req('GET', '/api/hardware/logs/camera')
            self.assertEqual(st, 200)
            data = json.loads(raw)
            self.assertTrue(data['ok'])
            self.assertEqual(len(data['lines']), 80)
            self.assertEqual(data['lines'][0], 'cam-log-20')
            self.assertEqual(data['lines'][-1], 'cam-log-99')

            # Unsupported target -> 400
            st, raw = self._req('GET', '/api/hardware/logs/invalid_target')
            self.assertEqual(st, 400)
            self.assertFalse(json.loads(raw)['ok'])

    def test_path_traversal_protection(self):
        for bad_path in (
            '/static/..%2Fserver.py',
            '/api/maps/..%2F..%2Fetc%2Fpasswd.png',
            '/api/faces/image/..%2Fserver.py',
        ):
            st, _ = self._req('GET', bad_path)
            self.assertIn(st, (400, 404), f'Path traversal not blocked for {bad_path}: got {st}')

    def test_unhandled_exception_returns_json_500(self):
        with mock.patch.object(self.srv, 'load_hw_config', side_effect=RuntimeError('boom')):
            st, raw = self._req('GET', '/api/hardware/config')
            self.assertEqual(st, 500)
            data = json.loads(raw)
            self.assertFalse(data['ok'])
            self.assertIn('boom', data['error'])


if __name__ == '__main__':
    unittest.main()
