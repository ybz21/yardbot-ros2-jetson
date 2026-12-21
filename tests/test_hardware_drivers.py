#!/usr/bin/env python3
"""
Unit tests for src/hardware_drivers/ (ROS 2 independent, mocks rclpy/cv2).
Run:
  python3 -m unittest tests/test_hardware_drivers.py
"""
import importlib
import json
import math
import os
import signal
import socket
import struct
import sys
import tempfile
import time
import types
import unittest
from unittest import mock

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
HW_DIR = os.path.join(REPO_ROOT, 'src', 'hardware_drivers')
if HW_DIR not in sys.path:
    sys.path.insert(0, HW_DIR)


# ---------------------------------------------------------------------------
# Lightweight ROS 2 & OpenCV Stubs (so tests run without ROS 2 installed)
# ---------------------------------------------------------------------------
class _FakeParam:
    def __init__(self, value):
        self.value = value


class _FakeLogger:
    def __init__(self):
        self.messages = []

    def info(self, msg):
        self.messages.append(('info', str(msg)))

    def warn(self, msg):
        self.messages.append(('warn', str(msg)))

    def error(self, msg):
        self.messages.append(('error', str(msg)))


class _FakeClock:
    class _Now:
        def to_msg(self):
            return types.SimpleNamespace(sec=1, nanosec=0)

    def now(self):
        return self._Now()


class _FakePublisher:
    def __init__(self, msg_type, topic, qos):
        self.msg_type = msg_type
        self.topic = topic
        self.qos = qos
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


class _FakeNode:
    _param_overrides = {}

    def __init__(self, name):
        self.node_name = name
        self._params = {}
        self._logger = _FakeLogger()
        self._clock = _FakeClock()
        self._publishers = {}
        self._subscriptions = []
        self._timers = []
        self.destroyed = False

    def declare_parameter(self, name, default_value):
        val = self._param_overrides.get(name, default_value)
        self._params[name] = _FakeParam(val)
        return self._params[name]

    def get_parameter(self, name):
        return self._params[name]

    def create_publisher(self, msg_type, topic, qos):
        pub = _FakePublisher(msg_type, topic, qos)
        self._publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic, cb, qos):
        self._subscriptions.append((msg_type, topic, cb, qos))
        return types.SimpleNamespace(topic=topic, cb=cb)

    def create_timer(self, period, cb):
        self._timers.append((period, cb))
        return types.SimpleNamespace(period=period, cb=cb)

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def destroy_node(self):
        self.destroyed = True


class _FakeString:
    def __init__(self, data=''):
        self.data = data


class _FakeImage:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id='')
        self.data = b''


class _FakeTwist:
    def __init__(self, vx=0.0, wz=0.0):
        self.linear = types.SimpleNamespace(x=vx, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=wz)


class _FakeTransformStamped:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id='')
        self.child_frame_id = ''
        self.transform = types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )


class _FakeOdometry:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id='')
        self.child_frame_id = ''
        self.pose = types.SimpleNamespace(
            pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            )
        )
        self.twist = types.SimpleNamespace(
            twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            )
        )


class _FakeTransformBroadcaster:
    def __init__(self, node):
        self.node = node
        self.transforms = []

    def sendTransform(self, t):
        self.transforms.append(t)


class _FakeCvBridge:
    def cv2_to_imgmsg(self, frame, encoding='bgr8'):
        img = _FakeImage()
        img.encoding = encoding
        img.frame = frame
        return img


def _install_stubs():
    rclpy_mod = types.ModuleType('rclpy')
    rclpy_mod.init = lambda args=None: None
    rclpy_mod.spin = lambda node: None
    rclpy_mod.shutdown = lambda: None
    rclpy_mod.ok = lambda: True

    rclpy_node_mod = types.ModuleType('rclpy.node')
    rclpy_node_mod.Node = _FakeNode

    std_msgs_mod = types.ModuleType('std_msgs')
    std_msgs_msg_mod = types.ModuleType('std_msgs.msg')
    std_msgs_msg_mod.String = _FakeString

    sensor_msgs_mod = types.ModuleType('sensor_msgs')
    sensor_msgs_msg_mod = types.ModuleType('sensor_msgs.msg')
    sensor_msgs_msg_mod.Image = _FakeImage

    geom_msgs_mod = types.ModuleType('geometry_msgs')
    geom_msgs_msg_mod = types.ModuleType('geometry_msgs.msg')
    geom_msgs_msg_mod.Twist = _FakeTwist
    geom_msgs_msg_mod.TransformStamped = _FakeTransformStamped

    nav_msgs_mod = types.ModuleType('nav_msgs')
    nav_msgs_msg_mod = types.ModuleType('nav_msgs.msg')
    nav_msgs_msg_mod.Odometry = _FakeOdometry

    tf2_ros_mod = types.ModuleType('tf2_ros')
    tf2_ros_mod.TransformBroadcaster = _FakeTransformBroadcaster

    cv_bridge_mod = types.ModuleType('cv_bridge')
    cv_bridge_mod.CvBridge = _FakeCvBridge

    cv2_mod = types.ModuleType('cv2')
    cv2_mod.CAP_V4L2 = 200
    cv2_mod.CAP_PROP_FOURCC = 6
    cv2_mod.CAP_PROP_FRAME_WIDTH = 3
    cv2_mod.CAP_PROP_FRAME_HEIGHT = 4
    cv2_mod.CAP_PROP_FPS = 5
    cv2_mod.CAP_PROP_BUFFERSIZE = 38
    cv2_mod.VideoWriter_fourcc = lambda *chars: ''.join(chars)
    cv2_mod.VideoCapture = mock.MagicMock()

    stubs = {
        'rclpy': rclpy_mod,
        'rclpy.node': rclpy_node_mod,
        'std_msgs': std_msgs_mod,
        'std_msgs.msg': std_msgs_msg_mod,
        'sensor_msgs': sensor_msgs_mod,
        'sensor_msgs.msg': sensor_msgs_msg_mod,
        'geometry_msgs': geom_msgs_mod,
        'geometry_msgs.msg': geom_msgs_msg_mod,
        'nav_msgs': nav_msgs_mod,
        'nav_msgs.msg': nav_msgs_msg_mod,
        'tf2_ros': tf2_ros_mod,
        'cv_bridge': cv_bridge_mod,
        'cv2': cv2_mod,
    }
    for name, mod in stubs.items():
        sys.modules[name] = mod


_install_stubs()

import hardware_sniffer  # noqa: E402
import lidar_driver      # noqa: E402
import chassis_driver    # noqa: E402
import camera_driver     # noqa: E402


# ---------------------------------------------------------------------------
# 1. Hardware Sniffer Tests
# ---------------------------------------------------------------------------
class TestHardwareSniffer(unittest.TestCase):
    def test_sniff_all_structure(self):
        result = hardware_sniffer.sniff_all()
        self.assertIsInstance(result, dict)
        self.assertTrue({'cameras', 'lidars', 'chassis', 'usb_devices', 'extra_sensors', 'recommended_config', 'summary'}.issubset(result.keys()))
        self.assertIsInstance(result['cameras'], list)
        self.assertIsInstance(result['lidars'], list)
        self.assertIsInstance(result['chassis'], list)
        self.assertIsInstance(result['usb_devices'], list)
        self.assertIsInstance(result['extra_sensors'], dict)

    def test_missing_sys_paths_never_raise(self):
        with mock.patch.object(hardware_sniffer.glob, 'glob', side_effect=OSError('no /sys')):
            result = hardware_sniffer.sniff_all()
            self.assertEqual(result['cameras'], [])
            self.assertEqual(result['lidars'], [])
            self.assertEqual(result['chassis'], [])

        info, meta = hardware_sniffer._usb_info_for_tty('/dev/nonexistent_tty999')
        self.assertIn('内置串口', info)
        self.assertEqual(meta['vid'], '')

    def test_usb_chipset_identification(self):
        chip, note = hardware_sniffer.identify_usb_chipset('10c4', 'ea60')
        self.assertIn('CP210', chip)
        self.assertIn('RPLIDAR', note)

        chip2, _ = hardware_sniffer.identify_usb_chipset('1a86', '7523')
        self.assertEqual(chip2, 'CH340')

        chip3, _ = hardware_sniffer.identify_usb_chipset('0403', '6001')
        self.assertIn('FT232', chip3)

        chip4, _ = hardware_sniffer.identify_usb_chipset('0483', '5740')
        self.assertIn('STM32', chip4)

        chip_unknown, _ = hardware_sniffer.identify_usb_chipset('ffff', '0000')
        self.assertEqual(chip_unknown, '')

    def test_can_details_parsing_and_probe(self):
        sample_ip_out = (
            '3: can0: <NOARP,UP,LOWER_UP,ECHO> mtu 16 qdisc pfifo_fast state UP mode DEFAULT\n'
            '    link/can  promiscuity 0 minmtu 0 maxmtu 0\n'
            '    can state ERROR-ACTIVE restart-ms 0\n'
            '    bitrate 500000 sample-point 0.875\n'
        )
        parsed = hardware_sniffer._parse_can_details(sample_ip_out)
        self.assertEqual(parsed['bitrate'], 500000)
        self.assertEqual(parsed['can_state'], 'ERROR-ACTIVE')

        fake_run = mock.Mock(return_value=types.SimpleNamespace(returncode=0, stdout=sample_ip_out))
        with tempfile.TemporaryDirectory() as tmpdir:
            can_dir = os.path.join(tmpdir, 'can0')
            os.makedirs(can_dir)
            with open(os.path.join(can_dir, 'operstate'), 'w') as f:
                f.write('up\n')
            info = hardware_sniffer._probe_can_interface(can_dir, run_fn=fake_run)
            self.assertEqual(info['device'], 'can0')
            self.assertEqual(info['type'], 'SocketCAN')
            self.assertEqual(info['bitrate'], 500000)
            self.assertEqual(info['can_state'], 'ERROR-ACTIVE')
            self.assertIn('500 kbps', info['info'])
            self.assertIn('已就绪', info['status'])


# ---------------------------------------------------------------------------
# 2. Chassis Driver Tests (UART encoding/decoding, clamping, watchdog, CAN)
# ---------------------------------------------------------------------------
class TestChassisDriver(unittest.TestCase):
    def setUp(self):
        _FakeNode._param_overrides = {}

    def tearDown(self):
        _FakeNode._param_overrides = {}

    def test_encode_uart_frame_and_checksum(self):
        frame = chassis_driver.encode_uart_frame(0.35, -0.75)
        self.assertEqual(len(frame), 7)
        self.assertEqual(frame[0], 0xAA)
        self.assertEqual(frame[1], 0x55)
        expected_chk = chassis_driver.xor_checksum(frame[:6])
        self.assertEqual(frame[6], expected_chk)

        decoded = chassis_driver.decode_uart_odom(frame)
        self.assertIsNotNone(decoded)
        self.assertAlmostEqual(decoded['vx'], 0.35, places=3)
        self.assertAlmostEqual(decoded['wz'], -0.75, places=3)

    def test_encode_uart_frame_clamping_and_nan(self):
        # Exceeds default max_vx=0.6, max_wz=1.5
        frame = chassis_driver.encode_uart_frame(5.0, -9.0)
        decoded = chassis_driver.decode_uart_odom(frame)
        self.assertAlmostEqual(decoded['vx'], 0.6, places=3)
        self.assertAlmostEqual(decoded['wz'], -1.5, places=3)

        # NaN / Inf sanitized to 0.0
        frame_nan = chassis_driver.encode_uart_frame(float('nan'), float('inf'))
        decoded_nan = chassis_driver.decode_uart_odom(frame_nan)
        self.assertEqual(decoded_nan['vx'], 0.0)
        self.assertEqual(decoded_nan['wz'], 0.0)

    def test_decode_uart_odom_rejects_bad_frames(self):
        valid = chassis_driver.encode_uart_frame(0.2, 0.4)
        # Leading garbage before header is still parsed
        noisy = b'\x00\xff\x12' + valid
        self.assertIsNotNone(chassis_driver.decode_uart_odom(noisy))

        # Corrupted checksum rejected
        bad_chk = valid[:6] + bytes([valid[6] ^ 0xFF])
        self.assertIsNone(chassis_driver.decode_uart_odom(bad_chk))

        # Wrong header rejected
        bad_hdr = b'\xBB\x55' + valid[2:]
        self.assertIsNone(chassis_driver.decode_uart_odom(bad_hdr))

        # Truncated frame rejected
        self.assertIsNone(chassis_driver.decode_uart_odom(valid[:4]))

    def test_watchdog_zeroes_velocity_and_sends_stop_frame(self):
        _FakeNode._param_overrides = {'protocol': 'bench_mock', 'watchdog_timeout': 0.5}
        node = chassis_driver.RealChassisDriver()
        fake_ser = mock.MagicMock()
        fake_ser.is_open = True
        fake_ser.in_waiting = 0
        node.protocol = 'uart'
        node.ser = fake_ser

        # Receive a command exceeding limits -> should clamp to max_vx=0.6, max_wz=1.5
        node.cmd_cb(_FakeTwist(vx=1.2, wz=-2.5))
        self.assertAlmostEqual(node.vx, 0.6, places=3)
        self.assertAlmostEqual(node.wz, -1.5, places=3)
        self.assertEqual(fake_ser.write.call_count, 1)

        # Simulate > 0.5s elapsed without new /cmd_vel
        node.last_cmd_t = time.monotonic() - 0.6
        node.update_loop()

        self.assertEqual(node.vx, 0.0)
        self.assertEqual(node.wz, 0.0)
        self.assertTrue(node.watchdog_triggered)
        self.assertEqual(fake_ser.write.call_count, 2)
        stop_frame = fake_ser.write.call_args_list[-1][0][0]
        self.assertEqual(stop_frame, chassis_driver.encode_uart_frame(0.0, 0.0))

        # Status JSON check
        node.publish_status()
        status_pub = node._publishers['/hardware/chassis/status']
        self.assertEqual(len(status_pub.published), 1)
        payload = json.loads(status_pub.published[0].data)
        self.assertTrue(payload['watchdog_triggered'])
        self.assertEqual(payload['max_vx'], 0.6)
        self.assertEqual(payload['max_wz'], 1.5)

        # Graceful shutdown sends stop frame and closes serial
        node.destroy_node()
        self.assertEqual(fake_ser.write.call_count, 3)
        fake_ser.close.assert_called_once()

    def test_socketcan_graceful_degradation(self):
        _FakeNode._param_overrides = {'protocol': 'can', 'port': 'can_nonexistent0'}
        # Ensure python-can is unavailable and AF_CAN bind fails -> degrades cleanly to bench_mock
        with mock.patch.dict(sys.modules, {'can': None}):
            with mock.patch.object(socket, 'socket', side_effect=OSError('No such device')):
                node = chassis_driver.RealChassisDriver()
                self.assertEqual(node.protocol, 'bench_mock')
                self.assertFalse(node.connected)
                self.assertGreaterEqual(node.errors, 1)
                node.destroy_node()

    def test_socketcan_af_can_send_frame(self):
        _FakeNode._param_overrides = {'protocol': 'bench_mock', 'can_id': 0x201}
        node = chassis_driver.RealChassisDriver()
        fake_sock = mock.MagicMock()
        node.protocol = 'can'
        node.can_sock = fake_sock
        ok = node.send_can_frame(0.4, 0.5)
        self.assertTrue(ok)
        fake_sock.send.assert_called_once()
        raw_frame = fake_sock.send.call_args[0][0]
        can_id, dlc, data = struct.unpack('=IB3x8s', raw_frame)
        self.assertEqual(can_id, 0x201)
        self.assertEqual(dlc, 8)
        self.assertEqual(data[:2], b'\xaa\x55')
        node.destroy_node()
        fake_sock.close.assert_called_once()


# ---------------------------------------------------------------------------
# 3. LiDAR Driver Tests (Pre-flight checks, backoff restart, signal cleanup)
# ---------------------------------------------------------------------------
class TestLidarDriver(unittest.TestCase):
    def test_check_serial_port_missing(self):
        ok, msg = lidar_driver.check_serial_port('/dev/ttyUSB_definitely_missing_99')
        self.assertFalse(ok)
        self.assertIn('不存在', msg)

    def test_check_serial_port_permission_denied(self):
        with tempfile.NamedTemporaryFile() as tf:
            with mock.patch.object(os, 'access', return_value=False):
                ok, msg = lidar_driver.check_serial_port(tf.name)
                self.assertFalse(ok)
                self.assertIn('sudo chmod 666', msg)
                self.assertIn('dialout', msg)

    def test_check_ros2_package(self):
        # Missing ros2 CLI
        ok, msg = lidar_driver.check_ros2_package('rplidar', which_fn=lambda _: None)
        self.assertFalse(ok)
        self.assertIn('ros2', msg)

        # Missing rplidar_ros package
        fake_fail = mock.Mock(return_value=types.SimpleNamespace(returncode=1, stdout='', stderr='not found'))
        ok, msg = lidar_driver.check_ros2_package('rplidar', which_fn=lambda _: '/opt/ros/bin/ros2', run_fn=fake_fail)
        self.assertFalse(ok)
        self.assertIn('rplidar_ros', msg)

        # Installed ydlidar_ros2_driver package
        fake_ok = mock.Mock(return_value=types.SimpleNamespace(returncode=0, stdout='/opt/ros', stderr=''))
        ok, msg = lidar_driver.check_ros2_package('ydlidar', which_fn=lambda _: '/opt/ros/bin/ros2', run_fn=fake_ok)
        self.assertTrue(ok)
        self.assertIn('ydlidar_ros2_driver', msg)

    def test_run_with_restart_max_5_crashes(self):
        sleeps = []

        class _CrashProc:
            pid = 99999

            def wait(self, timeout=None):
                return 2

            def poll(self):
                return 2

        popen_mock = mock.Mock(side_effect=lambda *a, **kw: _CrashProc())
        rc = lidar_driver.run_with_restart(
            ['ros2', 'run', 'rplidar_ros', 'rplidar_composition'],
            max_restarts=5,
            base_backoff=1.0,
            max_backoff=10.0,
            popen_fn=popen_mock,
            sleep_fn=sleeps.append,
            monotonic_fn=lambda: 100.0,
            install_signal_handlers=False,
        )
        self.assertEqual(rc, 2)
        # Initial launch + 5 restarts = 6 launches, 5 backoff sleeps
        self.assertEqual(popen_mock.call_count, 6)
        self.assertEqual(sleeps, [1.0, 2.0, 4.0, 8.0, 10.0])

    def test_terminate_process_cleans_up(self):
        proc = mock.MagicMock()
        proc.pid = 123456
        proc.poll.return_value = None
        proc.wait.side_effect = [TimeoutError('still alive'), 0]
        with mock.patch.object(os, 'getpgid', side_effect=OSError('no pgid')):
            lidar_driver.terminate_process(proc, sig=signal.SIGTERM, timeout=0.1)
        proc.send_signal.assert_called_once_with(signal.SIGTERM)
        proc.kill.assert_called_once()


# ---------------------------------------------------------------------------
# 4. Camera Driver Tests (Backoff, V4L2 fallback, timeout, status, release)
# ---------------------------------------------------------------------------
class _FakeFrame:
    shape = (480, 640, 3)


class TestCameraDriver(unittest.TestCase):
    def setUp(self):
        _FakeNode._param_overrides = {}

    def tearDown(self):
        _FakeNode._param_overrides = {}

    def test_compute_backoff_1s_to_5s(self):
        self.assertEqual(camera_driver.compute_backoff(1, 1.0, 5.0), 1.0)
        self.assertEqual(camera_driver.compute_backoff(2, 1.0, 5.0), 2.0)
        self.assertEqual(camera_driver.compute_backoff(3, 1.0, 5.0), 4.0)
        self.assertEqual(camera_driver.compute_backoff(4, 1.0, 5.0), 5.0)
        self.assertEqual(camera_driver.compute_backoff(8, 1.0, 5.0), 5.0)

    def test_startup_failure_does_not_crash_and_publishes_status(self):
        bad_cap = mock.MagicMock()
        bad_cap.isOpened.return_value = False
        with mock.patch.object(camera_driver.cv2, 'VideoCapture', return_value=bad_cap):
            node = camera_driver.RealCameraDriver()
            self.assertFalse(node.connected)
            self.assertEqual(node.reconnect_attempts, 1)
            self.assertEqual(node.errors, 1)

            node.publish_status()
            status_pub = node._publishers['/hardware/camera/status']
            self.assertEqual(len(status_pub.published), 1)
            payload = json.loads(status_pub.published[0].data)
            self.assertEqual(payload['connected'], False)
            self.assertEqual(payload['fps'], 0.0)
            self.assertEqual(payload['resolution'], '640x480')
            self.assertEqual(payload['device'], '/dev/video0')
            self.assertEqual(payload['errors'], 1)
            node.destroy_node()

    def test_v4l2_mjpg_to_yuyv_fallback_and_graceful_release(self):
        # First VideoCapture (MJPG) fails read(), second VideoCapture (YUYV) succeeds
        mjpg_cap = mock.MagicMock()
        mjpg_cap.isOpened.return_value = True
        mjpg_cap.read.return_value = (False, None)

        yuyv_cap = mock.MagicMock()
        yuyv_cap.isOpened.return_value = True
        yuyv_cap.read.return_value = (True, _FakeFrame())

        with mock.patch.object(camera_driver.cv2, 'VideoCapture', side_effect=[mjpg_cap, yuyv_cap]):
            node = camera_driver.RealCameraDriver()
            self.assertTrue(node.connected)
            self.assertEqual(node.pixel_format, 'YUYV')
            mjpg_cap.release.assert_called()

            # Simulate frame read timeout -> should disconnect and release capture
            yuyv_cap.read.return_value = (False, None)
            node.last_frame_time = time.monotonic() - 10.0
            node.capture_and_pub()
            self.assertFalse(node.connected)
            self.assertGreaterEqual(node.errors, 1)
            yuyv_cap.release.assert_called()

            node.destroy_node()


class TestUniversalSnifferExtensions(unittest.TestCase):
    def test_classify_usb_device_fingerprints(self):
        c1 = hardware_sniffer.classify_usb_device('8086', '0b07', 'Intel RealSense D435')
        self.assertEqual(c1['category'], 'camera')
        self.assertEqual(c1['confidence'], 'high')

        c2 = hardware_sniffer.classify_usb_device('10c4', 'ea60', 'CP2102 USB to UART')
        self.assertEqual(c2['category'], 'lidar')

        c3 = hardware_sniffer.classify_usb_device('0483', '5740', 'STM32 Virtual COM')
        self.assertEqual(c3['category'], 'chassis')

        c4 = hardware_sniffer.classify_usb_device('1546', '01a8', 'u-blox GNSS')
        self.assertEqual(c4['category'], 'gps')

    def test_recommend_config_avoids_port_collision(self):
        report = {
            'cameras': [{'device': '/dev/video0', 'index': 0, 'name': 'Logitech C920', 'readable': True}],
            'lidars': [
                {'device': '/dev/ttyUSB0', 'usb_vid': '10c4', 'category': 'lidar', 'readable': True, 'recommended_brand': 'rplidar', 'recommended_baudrate': 115200, 'role_guess': '2D 激光雷达'},
            ],
            'chassis': [
                {'device': '/dev/ttyUSB0', 'type': 'UART/Serial', 'usb_vid': '10c4', 'readable': True},
                {'device': '/dev/ttyTHS0', 'type': 'UART/Serial', 'usb_vid': '', 'readable': True, 'role_guess': '板载 UART'},
            ],
        }
        rec = hardware_sniffer.recommend_config(report)
        self.assertEqual(rec['camera']['device'], '/dev/video0')
        self.assertEqual(rec['lidar']['port'], '/dev/ttyUSB0')
        self.assertEqual(rec['chassis']['port'], '/dev/ttyTHS0')
        self.assertEqual(rec['chassis']['protocol'], 'uart')
        self.assertEqual(len(rec['reasons']), 3)

    def test_diff_snapshots_detects_newly_plugged_sensor(self):
        before = {'cameras': [], 'lidars': [], 'chassis': [], 'usb_devices': []}
        after = {
            'cameras': [],
            'lidars': [{'device': '/dev/ttyUSB1', 'info': 'CP2102 (10c4:ea60)', 'category': 'lidar', 'role_guess': '2D 激光雷达'}],
            'chassis': [],
            'usb_devices': [{'bus_id': '1-2', 'vid_pid': '10c4:ea60', 'product': 'CP2102', 'category': 'lidar', 'role_guess': '2D 激光雷达'}],
        }
        diff = hardware_sniffer.diff_snapshots(before, after)
        self.assertEqual(len(diff['added']), 2)
        self.assertEqual(len(diff['removed']), 0)
        self.assertIn('/dev/ttyUSB1', diff['summary'])

    def test_generate_ai_prompt_contains_contracts_and_devices(self):
        report = {
            'cameras': [{'device': '/dev/video0', 'name': 'USB Cam', 'status': '可用'}],
            'lidars': [{'device': '/dev/ttyUSB0', 'info': 'CP2102', 'status': '可读写'}],
            'chassis': [],
            'usb_devices': [],
            'extra_sensors': {'audio': [], 'network': [], 'i2c': [], 'gpio_spi': []},
            'recommended_config': {'reasons': ['摄像头推荐 /dev/video0']},
        }
        prompt = hardware_sniffer.generate_ai_prompt(report, user_goal='接入 LD19 雷达')
        self.assertIn('接入 LD19 雷达', prompt)
        self.assertIn('/dev/video0', prompt)
        self.assertIn('/dev/ttyUSB0', prompt)
        self.assertIn('src/hardware_drivers/lidar_driver.py', prompt)
        self.assertIn('python3 -m unittest discover -s tests -v', prompt)

    def test_multi_brand_lidar_commands(self):
        for brand, expected_pkg in (
            ('rplidar', 'rplidar_ros'),
            ('lds01', 'hls_lfcd_lds_driver'),
            ('hokuyo', 'urg_node'),
            ('ldlidar', 'ldlidar_stl_ros2'),
            ('ydlidar', 'ydlidar_ros2_driver'),
        ):
            self.assertEqual(lidar_driver.BRAND_PACKAGES[brand], expected_pkg)
            cmd = lidar_driver.build_lidar_command(brand, '/dev/ttyUSB0', 230400, 'laser_link')
            self.assertIn(expected_pkg, cmd)
            self.assertIn('frame_id:=laser_link' if brand != 'hokuyo' else 'laser_frame_id:=laser_link', cmd)

    def test_multi_camera_csi_pipeline_and_types(self):
        pipe = camera_driver.build_csi_gstreamer_pipeline(sensor_id=1, width=1280, height=720, fps=30, flip_method=2)
        self.assertIn('nvarguscamerasrc sensor-id=1', pipe)
        self.assertIn('width=(int)1280', pipe)
        self.assertIn('flip-method=2', pipe)
        for ctype in ('usb_v4l2', 'jetson_csi', 'rtsp', 'realsense', 'orbbec'):
            self.assertIn(ctype, camera_driver.CAMERA_TYPES)


if __name__ == '__main__':
    unittest.main()
