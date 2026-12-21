#!/usr/bin/env python3
"""Contract & build integrity tests for YardBot React + Vite Frontend (/#/ hash routes + /api/v1/*)."""
import json
import os
import unittest


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRONTEND_DIR = os.path.join(REPO_ROOT, 'src', 'yardbot_web', 'frontend')
SRC_DIR = os.path.join(FRONTEND_DIR, 'src')
DIST_DIR = os.path.join(FRONTEND_DIR, 'dist')


class TestReactFrontend(unittest.TestCase):
    def test_package_json_and_vite_config_exist(self):
        pkg_path = os.path.join(FRONTEND_DIR, 'package.json')
        self.assertTrue(os.path.isfile(pkg_path))
        with open(pkg_path, 'r', encoding='utf-8') as f:
            pkg = json.load(f)
        self.assertIn('react', pkg.get('dependencies', {}))
        self.assertIn('vite', pkg.get('devDependencies', {}))
        self.assertTrue(os.path.isfile(os.path.join(FRONTEND_DIR, 'vite.config.js')))

    def test_prebuilt_dist_bundle_exists_for_single_port_hosting(self):
        index_html = os.path.join(DIST_DIR, 'index.html')
        self.assertTrue(os.path.isfile(index_html), 'React dist/index.html missing; run npm run build')
        with open(index_html, 'r', encoding='utf-8') as f:
            html = f.read()
        self.assertIn('<div id="root"></div>', html)
        assets_dir = os.path.join(DIST_DIR, 'assets')
        self.assertTrue(os.path.isdir(assets_dir))
        js_files = [fn for fn in os.listdir(assets_dir) if fn.endswith('.js')]
        css_files = [fn for fn in os.listdir(assets_dir) if fn.endswith('.css')]
        self.assertTrue(len(js_files) >= 1, 'Expected built JS bundle in dist/assets')
        self.assertTrue(len(css_files) >= 1, 'Expected built CSS bundle in dist/assets')

    def test_hash_routing_and_api_v1_prefix(self):
        with open(os.path.join(SRC_DIR, 'api.js'), 'r', encoding='utf-8') as f:
            api_js = f.read()
        self.assertIn("API_PREFIX = '/api/v1'", api_js)

        with open(os.path.join(SRC_DIR, 'App.jsx'), 'r', encoding='utf-8') as f:
            app_jsx = f.read()
        for route in ('#/mapping', '#/navigation', '#/faces', '#/hardware'):
            self.assertIn(route, app_jsx)
        self.assertIn('window.location.hash', app_jsx)
        self.assertIn('hashchange', app_jsx)
        self.assertIn('/docs', app_jsx)

    def test_all_four_pages_and_vibe_coder_wizard_present(self):
        for page in ('MappingPage.jsx', 'NavigationPage.jsx', 'FacesPage.jsx', 'HardwarePage.jsx'):
            self.assertTrue(os.path.isfile(os.path.join(SRC_DIR, 'pages', page)))
        with open(os.path.join(SRC_DIR, 'pages', 'HardwarePage.jsx'), 'r', encoding='utf-8') as f:
            hw_jsx = f.read()
        for endpoint in (
            '/hardware/sniff',
            '/hardware/diff/baseline',
            '/hardware/diff/compare',
            '/hardware/ai_prompt',
            '/hardware/auto_apply',
            '/hardware/bringup_all',
            '/hardware/stop_all',
        ):
            self.assertIn(endpoint, hw_jsx)

    def test_mjpeg_streams_replace_snapshot_polling_with_error_fallback(self):
        mjpeg_comp = os.path.join(SRC_DIR, 'components', 'MjpegStream.jsx')
        self.assertTrue(os.path.isfile(mjpeg_comp), 'MjpegStream.jsx fallback component missing')
        with open(mjpeg_comp, 'r', encoding='utf-8') as f:
            mjpeg_src = f.read()
        self.assertIn('onError', mjpeg_src)

        checks = {
            os.path.join(SRC_DIR, 'App.jsx'): ("apiUrl('/stream/camera')", "apiUrl('/stream/gazebo')"),
            os.path.join(SRC_DIR, 'pages', 'MappingPage.jsx'): ("apiUrl('/stream/camera')", "apiUrl('/stream/gazebo')"),
            os.path.join(SRC_DIR, 'pages', 'NavigationPage.jsx'): ("apiUrl('/stream/camera')", "apiUrl('/stream/gazebo')"),
            os.path.join(SRC_DIR, 'pages', 'HardwarePage.jsx'): ("apiUrl('/stream/camera')",),
        }
        for filepath, expected_urls in checks.items():
            with open(filepath, 'r', encoding='utf-8') as f:
                content = f.read()
            for url in expected_urls:
                self.assertIn(url, content, f'{url} missing in {os.path.basename(filepath)}')
            self.assertNotIn(
                '/camera/snapshot.jpg',
                content,
                f'Legacy camera snapshot polling still present in {os.path.basename(filepath)}',
            )
            self.assertNotIn(
                '/gazebo/snapshot.jpg',
                content,
                f'Legacy gazebo snapshot polling still present in {os.path.basename(filepath)}',
            )

    def test_websocket_state_fallback_staged_boot_and_system_checkup(self):
        with open(os.path.join(SRC_DIR, 'App.jsx'), 'r', encoding='utf-8') as f:
            app_jsx = f.read()

        # WebSocket-first + HTTP /state fallback
        self.assertIn('/api/v1/ws/state', app_jsx)
        self.assertIn('new WebSocket', app_jsx)
        self.assertIn("apiUrl('/state')", app_jsx)

        # 4-stage simulation boot progress bar
        for stage_text in (
            '1. 启动 Gazebo 3D',
            '2. 生成机器人与小猫',
            '3. 等待 /scan 与 /odom',
            '4. 就绪',
        ):
            self.assertIn(stage_text, app_jsx)

        # Topbar system checkup modal & copy-to-AI report
        self.assertIn('/system/checkup', app_jsx)
        self.assertIn('🩺 系统体检', app_jsx)
        self.assertIn('复制体检报告给 AI', app_jsx)

    def test_tts_greeting_and_stranger_webhook_schedule_config(self):
        with open(os.path.join(SRC_DIR, 'pages', 'NavigationPage.jsx'), 'r', encoding='utf-8') as f:
            nav_jsx = f.read()

        for token in (
            '/faces/config',
            'tts_enabled',
            '/tts/test',
            '语音播报打招呼',
            '试听',
            '/alerts/config',
            'webhook_enabled',
            'webhook_url',
            'schedule_enabled',
            'schedule_interval_min',
        ):
            self.assertIn(token, nav_jsx, f'{token} missing in NavigationPage.jsx')

    def test_map_export_and_delete_in_mapping_page(self):
        with open(os.path.join(SRC_DIR, 'pages', 'MappingPage.jsx'), 'r', encoding='utf-8') as f:
            mapping_jsx = f.read()

        for token in (
            '/maps/${encodeURIComponent(m.name)}/export',
            '下载 ZIP',
            'download',
            '/maps/${encodeURIComponent(name)}',
            "'DELETE'",
            '删除',
        ):
            self.assertIn(token, mapping_jsx, f'{token} missing in MappingPage.jsx')

    def test_waypoint_list_and_snapshot_gallery_in_navigation_page(self):
        with open(os.path.join(SRC_DIR, 'pages', 'NavigationPage.jsx'), 'r', encoding='utf-8') as f:
            nav_jsx = f.read()

        for token in (
            'waypoint-list',
            'handleRemoveWaypoint',
            '抓拍留证相册',
            '/events/snapshots',
            "'DELETE'",
            'lightboxSnap',
            'snapshot-full-img',
        ):
            self.assertIn(token, nav_jsx, f'{token} missing in NavigationPage.jsx')

    def test_hardware_verify_in_hardware_page(self):
        with open(os.path.join(SRC_DIR, 'pages', 'HardwarePage.jsx'), 'r', encoding='utf-8') as f:
            hw_jsx = f.read()

        for token in (
            '/hardware/verify',
            '✅ 联调验收',
            'ready_for_mapping',
            'ready_for_navigation',
            'action_hint',
            '可建图',
            '可导航',
        ):
            self.assertIn(token, hw_jsx, f'{token} missing in HardwarePage.jsx')


if __name__ == '__main__':
    unittest.main()
