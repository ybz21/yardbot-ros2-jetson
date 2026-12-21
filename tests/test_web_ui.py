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


if __name__ == '__main__':
    unittest.main()
