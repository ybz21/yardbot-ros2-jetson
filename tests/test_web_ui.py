#!/usr/bin/env python3
"""Static & contract tests for YardBot Web Console frontend (index.html, style.css, app.js)."""
import os
import re
import shutil
import subprocess
import unittest
from html.parser import HTMLParser


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATIC_DIR = os.path.join(REPO_ROOT, 'src', 'yardbot_web', 'static')
INDEX_HTML = os.path.join(STATIC_DIR, 'index.html')
STYLE_CSS = os.path.join(STATIC_DIR, 'style.css')
APP_JS = os.path.join(STATIC_DIR, 'app.js')


class HtmlInspector(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.duplicate_ids = []
        self.onclick_handlers = []
        self.event_handlers = []

    def handle_starttag(self, tag, attrs):
        for k, v in attrs:
            if k == 'id' and v:
                if v in self.ids:
                    self.duplicate_ids.append(v)
                self.ids.add(v)
            if k == 'onclick' and v:
                self.onclick_handlers.append(v)
            if k in ('onclick', 'onchange', 'onmousedown', 'onmouseup') and v:
                self.event_handlers.append((k, v))


class TestWebUI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(INDEX_HTML, 'r', encoding='utf-8') as f:
            cls.html = f.read()
        with open(STYLE_CSS, 'r', encoding='utf-8') as f:
            cls.css = f.read()
        with open(APP_JS, 'r', encoding='utf-8') as f:
            cls.js = f.read()

        cls.inspector = HtmlInspector()
        cls.inspector.feed(cls.html)

        # Collect top-level / named function definitions in app.js
        cls.js_functions = set(re.findall(r'\b(?:async\s+)?function\s+([A-Za-z_$][A-Za-z0-9_$]*)\s*\(', cls.js))

    def test_no_duplicate_ids_in_html(self):
        self.assertEqual(
            self.inspector.duplicate_ids,
            [],
            f'Duplicate element IDs found in index.html: {self.inspector.duplicate_ids}',
        )

    def test_all_get_element_by_id_exist_in_html(self):
        js_ids = set(re.findall(r"getElementById\(\s*['\"]([A-Za-z0-9_-]+)['\"]\s*\)", self.js))
        self.assertTrue(len(js_ids) > 10, 'Expected getElementById references in app.js')
        missing = sorted(js_ids - self.inspector.ids)
        self.assertEqual(
            missing,
            [],
            f'IDs referenced by app.js getElementById(...) missing from index.html: {missing}',
        )

        # Verify dynamic ID prefixes used in app.js exist for all targets/tabs
        for target in ('camera', 'lidar', 'chassis'):
            self.assertIn(f'hw-st-{target}', self.inspector.ids)
        for tab in ('mapping', 'navigation', 'faces', 'hardware'):
            self.assertIn(f'tab-{tab}', self.inspector.ids)

    def test_all_onclick_functions_defined_in_app_js(self):
        self.assertTrue(len(self.inspector.onclick_handlers) > 10, 'Expected onclick handlers in index.html')
        missing = []
        for handler in self.inspector.onclick_handlers:
            # Extract function call identifiers like foo(...)
            for fn in re.findall(r'(?<![.\w])([A-Za-z_$][A-Za-z0-9_$]*)\s*\(', handler):
                if fn not in self.js_functions:
                    missing.append((fn, handler))
        self.assertEqual(
            missing,
            [],
            f'Functions referenced by onclick in index.html not defined in app.js: {missing}',
        )

    def test_all_dom_event_handlers_defined_in_app_js(self):
        missing = []
        for attr, handler in self.inspector.event_handlers:
            for fn in re.findall(r'(?<![.\w])([A-Za-z_$][A-Za-z0-9_$]*)\s*\(', handler):
                if fn not in self.js_functions:
                    missing.append((attr, fn, handler))
        self.assertEqual(
            missing,
            [],
            f'Functions referenced by inline event attributes missing in app.js: {missing}',
        )

    def test_app_js_syntax_with_node(self):
        node_bin = shutil.which('node')
        if not node_bin:
            self.skipTest('node not installed on this machine')
        res = subprocess.run([node_bin, '--check', APP_JS], capture_output=True, text=True)
        self.assertEqual(
            res.returncode,
            0,
            f'node --check failed for app.js:\nSTDOUT: {res.stdout}\nSTDERR: {res.stderr}',
        )

    def test_tab4_hardware_enhancements_wired(self):
        # Bringup all & stop all
        self.assertIn('/api/hardware/bringup_all', self.js)
        self.assertIn('/api/hardware/stop_all', self.js)
        self.assertIn('bringupAllHw()', self.html)
        self.assertIn('stopAllHw()', self.html)

        # Driver logs viewer for all 3 targets
        self.assertIn('/api/hardware/logs/', self.js)
        for target in ('camera', 'lidar', 'chassis'):
            self.assertIn(f"openHwLogs('{target}')", self.html)
        self.assertIn('hw-log-modal', self.inspector.ids)

        # Config restore on load / Tab 4
        self.assertIn('/api/hardware/config', self.js)
        self.assertIn('loadHwConfig', self.js_functions)

        # Permission fix hint for readable === false
        self.assertIn('readable === false', self.js)
        self.assertIn('sudo usermod -aG dialout,video $USER', self.html)
        self.assertIn('hw-perm-banner', self.inspector.ids)

    def test_global_robustness_and_tab1_tab2_ux(self):
        # Disconnect / auto-reconnect banner after 3 consecutive failures
        self.assertIn('disconnect-banner', self.inspector.ids)
        self.assertIn('与 Jetson 控制台连接中断，正在自动重连...', self.html)
        self.assertIn('pollFailCount >= 3', self.js)

        # Simulation startup countdown/progress banner
        self.assertIn('sim-boot-banner', self.inspector.ids)
        self.assertIn('startSimBootProgress', self.js_functions)

        # Route persistence in Tab 2
        self.assertIn('/api/routes/save', self.js)
        self.assertIn('/api/routes', self.js)
        self.assertIn('saveCurrentRoute()', self.html)
        self.assertIn('loadSavedRoute()', self.html)

        # WASD + Space keyboard teleop in Tab 1
        self.assertIn("addEventListener('keydown'", self.js)
        self.assertIn("addEventListener('keyup'", self.js)
        self.assertIn('isEditableElement', self.js_functions)
        self.assertIn('/api/teleop', self.js)

        # Universal Sensor Sniffer & Vibe Coder Wizard in Tab 4
        self.assertIn('/api/hardware/diff/baseline', self.js)
        self.assertIn('/api/hardware/diff/compare', self.js)
        self.assertIn('/api/hardware/ai_prompt', self.js)
        self.assertIn('/api/hardware/auto_apply', self.js)
        self.assertIn('hw-universal-panel', self.inspector.ids)
        self.assertIn('captureDiffBaseline()', self.html)
        self.assertIn('compareDiffSnapshot()', self.html)
        self.assertIn('copyAiHardwarePrompt()', self.html)
        self.assertIn('autoApplyHwConfig()', self.html)


if __name__ == '__main__':
    unittest.main()
