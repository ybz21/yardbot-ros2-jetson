#!/usr/bin/env python3
"""Lightweight real-time Jetson Xavier NX & ROS 2 resource monitor HUD (Tkinter)."""
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from collections import deque
import tkinter as tk


TEGRA_RAM_RE = re.compile(r'RAM (\d+)/(\d+)MB')
TEGRA_SWAP_RE = re.compile(r'SWAP (\d+)/(\d+)MB')
TEGRA_CPU_RE = re.compile(r'CPU \[([^\]]+)\]')
TEGRA_EMC_RE = re.compile(r'EMC_FREQ (\d+)%')
TEGRA_GPU_RE = re.compile(r'GR3D_FREQ (\d+)%')
TEGRA_CPU_TEMP_RE = re.compile(r'CPU@([\d.]+)C')
TEGRA_GPU_TEMP_RE = re.compile(r'GPU@([\d.]+)C')
TEGRA_THERM_RE = re.compile(r'thermal@([\d.]+)C')
TEGRA_VDD_IN_RE = re.compile(r'VDD_IN (\d+)mW')
TEGRA_VDD_CG_RE = re.compile(r'VDD_CPU_GPU_CV (\d+)mW')
TEGRA_VDD_SOC_RE = re.compile(r'VDD_SOC (\d+)mW')

TARGET_PROCS = [
    ('gzserver', 'gzserver'),
    ('gzclient', 'gzclient'),
    ('rviz2', 'rviz2'),
    ('slam_toolbox', 'async_slam_tool'),
    ('auto_explorer', 'auto_explorer'),
    ('robot_state_pub', 'robot_state_pub'),
    ('ffmpeg', 'ffmpeg'),
]


def parse_tegrastats(line: str):
    data = {}
    m = TEGRA_RAM_RE.search(line)
    if m:
        data['ram_used_mb'] = int(m.group(1))
        data['ram_total_mb'] = int(m.group(2))
    m = TEGRA_SWAP_RE.search(line)
    if m:
        data['swap_used_mb'] = int(m.group(1))
        data['swap_total_mb'] = int(m.group(2))
    m = TEGRA_CPU_RE.search(line)
    if m:
        cores = []
        for item in m.group(1).split(','):
            item = item.strip()
            if '@' in item:
                pct_s, freq_s = item.split('@', 1)
                pct = int(pct_s.replace('%', ''))
                freq = int(freq_s)
                cores.append((pct, freq))
            else:
                cores.append((0, 0))
        data['cpu_cores'] = cores
        if cores:
            data['cpu_avg_pct'] = sum(c[0] for c in cores) / len(cores)
    m = TEGRA_EMC_RE.search(line)
    if m:
        data['emc_pct'] = int(m.group(1))
    m = TEGRA_GPU_RE.search(line)
    if m:
        data['gpu_pct'] = int(m.group(1))
    m = TEGRA_CPU_TEMP_RE.search(line)
    if m:
        data['cpu_temp_c'] = float(m.group(1))
    m = TEGRA_GPU_TEMP_RE.search(line)
    if m:
        data['gpu_temp_c'] = float(m.group(1))
    m = TEGRA_THERM_RE.search(line)
    if m:
        data['thermal_c'] = float(m.group(1))
    m = TEGRA_VDD_IN_RE.search(line)
    if m:
        data['vdd_in_w'] = int(m.group(1)) / 1000.0
    m = TEGRA_VDD_CG_RE.search(line)
    if m:
        data['vdd_cg_w'] = int(m.group(1)) / 1000.0
    m = TEGRA_VDD_SOC_RE.search(line)
    if m:
        data['vdd_soc_w'] = int(m.group(1)) / 1000.0
    return data


def sample_processes():
    """Return dict of label -> (cpu_pct, rss_mb) for key ROS 2 & sim processes."""
    stats = {label: [0.0, 0.0] for label, _ in TARGET_PROCS}
    try:
        out = subprocess.check_output(
            ['ps', '-eo', 'pcpu,rss,comm,args', '--no-headers'],
            text=True,
            timeout=1.5,
        )
        for line in out.splitlines():
            parts = line.strip().split(None, 3)
            if len(parts) < 3:
                continue
            cpu = float(parts[0])
            rss_mb = float(parts[1]) / 1024.0
            comm = parts[2]
            args = parts[3] if len(parts) > 3 else comm
            for label, key in TARGET_PROCS:
                if key in comm or key in args:
                    stats[label][0] += cpu
                    stats[label][1] += rss_mb
                    break
    except Exception:
        pass
    return {k: (round(v[0], 1), round(v[1], 1)) for k, v in stats.items()}


class JetsonMonitorHUD:
    def __init__(self, tegra_log: str, jsonl_out: str, summary_out: str):
        self.tegra_log = tegra_log
        self.jsonl_out = jsonl_out
        self.summary_out = summary_out
        self.running = True
        self.lock = threading.Lock()
        self.latest = {
            'ram_used_mb': 0, 'ram_total_mb': 6833,
            'swap_used_mb': 0, 'swap_total_mb': 3417,
            'cpu_cores': [(0, 1190)] * 6,
            'cpu_avg_pct': 0.0,
            'emc_pct': 0, 'gpu_pct': 0,
            'cpu_temp_c': 0.0, 'gpu_temp_c': 0.0, 'thermal_c': 0.0,
            'vdd_in_w': 0.0, 'vdd_cg_w': 0.0, 'vdd_soc_w': 0.0,
        }
        self.proc_stats = {label: (0.0, 0.0) for label, _ in TARGET_PROCS}
        self.hist_cpu = deque([0.0] * 60, maxlen=60)
        self.hist_ram = deque([0.0] * 60, maxlen=60)
        self.hist_pwr = deque([0.0] * 60, maxlen=60)
        self.records = []
        self.start_ts = time.time()

        self.root = tk.Tk()
        self.root.title('JetsonMonitorHUD')
        self.root.configure(bg='#11161f')
        self.root.geometry('1440x260+0+640')
        self.root.overrideredirect(False)

        self._build_ui()

        self.t_tegra = threading.Thread(target=self._tail_tegrastats, daemon=True)
        self.t_tegra.start()
        self.t_proc = threading.Thread(target=self._poll_procs, daemon=True)
        self.t_proc.start()

        signal.signal(signal.SIGINT, self._handle_stop)
        signal.signal(signal.SIGTERM, self._handle_stop)

    def _build_ui(self):
        bg = '#11161f'
        panel_bg = '#18202c'
        fg = '#e6edf3'
        muted = '#8b949e'
        font_title = ('DejaVu Sans Mono', 10, 'bold')
        font_mono = ('DejaVu Sans Mono', 9)
        font_small = ('DejaVu Sans Mono', 8)

        # Header strip
        hdr = tk.Frame(self.root, bg='#0d1117', height=26)
        hdr.pack(fill='x', side='top')
        hdr.pack_propagate(False)
        tk.Label(
            hdr,
            text='  JETSON XAVIER NX LIVE SYSTEM MONITOR  |  Ubuntu 20.04 arm64  |  ROS 2 Foxy + Gazebo 11 + slam_toolbox  |  MODE_20W_6CORE',
            bg='#0d1117', fg='#58a6ff', font=('DejaVu Sans Mono', 9, 'bold'), anchor='w'
        ).pack(side='left', fill='y')
        self.lbl_clock = tk.Label(
            hdr, text='T+00:00  ', bg='#0d1117', fg='#3fb950',
            font=('DejaVu Sans Mono', 9, 'bold'), anchor='e'
        )
        self.lbl_clock.pack(side='right', fill='y')

        body = tk.Frame(self.root, bg=bg)
        body.pack(fill='both', expand=True, padx=6, pady=5)
        body.grid_columnconfigure(0, weight=27, uniform='col')
        body.grid_columnconfigure(1, weight=26, uniform='col')
        body.grid_columnconfigure(2, weight=23, uniform='col')
        body.grid_columnconfigure(3, weight=24, uniform='col')
        body.grid_rowconfigure(0, weight=1)

        # Col 0: 6-Core CPU
        f0 = tk.Frame(body, bg=panel_bg, bd=1, relief='solid', highlightbackground='#2d3748', highlightthickness=1)
        f0.grid(row=0, column=0, sticky='nsew', padx=3)
        self.lbl_cpu_hdr = tk.Label(f0, text='CPU (6-Core ARM64)  Avg: 0.0%', bg=panel_bg, fg='#79c0ff', font=font_title, anchor='w')
        self.lbl_cpu_hdr.pack(fill='x', padx=8, pady=(6, 4))
        self.cpu_canvas = tk.Canvas(f0, bg=panel_bg, highlightthickness=0, height=185)
        self.cpu_canvas.pack(fill='both', expand=True, padx=8, pady=(0, 6))

        # Col 1: RAM / SWAP / GPU / Thermal / Power
        f1 = tk.Frame(body, bg=panel_bg, bd=1, relief='solid', highlightbackground='#2d3748', highlightthickness=1)
        f1.grid(row=0, column=1, sticky='nsew', padx=3)
        tk.Label(f1, text='MEMORY / GPU / THERMAL / POWER', bg=panel_bg, fg='#f2cc60', font=font_title, anchor='w').pack(fill='x', padx=8, pady=(6, 4))
        self.mem_canvas = tk.Canvas(f1, bg=panel_bg, highlightthickness=0, height=185)
        self.mem_canvas.pack(fill='both', expand=True, padx=8, pady=(0, 6))

        # Col 2: Rolling Sparklines
        f2 = tk.Frame(body, bg=panel_bg, bd=1, relief='solid', highlightbackground='#2d3748', highlightthickness=1)
        f2.grid(row=0, column=2, sticky='nsew', padx=3)
        tk.Label(f2, text='LIVE TREND (60s)  CPU / RAM / PWR', bg=panel_bg, fg='#d2a8ff', font=font_title, anchor='w').pack(fill='x', padx=8, pady=(6, 4))
        self.chart_canvas = tk.Canvas(f2, bg='#0f141c', highlightthickness=0, height=185)
        self.chart_canvas.pack(fill='both', expand=True, padx=8, pady=(0, 6))

        # Col 3: ROS 2 Process Table
        f3 = tk.Frame(body, bg=panel_bg, bd=1, relief='solid', highlightbackground='#2d3748', highlightthickness=1)
        f3.grid(row=0, column=3, sticky='nsew', padx=3)
        tk.Label(f3, text='ROS 2 & SIM PROCESSES', bg=panel_bg, fg='#56d364', font=font_title, anchor='w').pack(fill='x', padx=8, pady=(6, 4))
        self.proc_canvas = tk.Canvas(f3, bg=panel_bg, highlightthickness=0, height=185)
        self.proc_canvas.pack(fill='both', expand=True, padx=8, pady=(0, 6))

    def _tail_tegrastats(self):
        # Wait for log file to appear
        while self.running and not os.path.exists(self.tegra_log):
            time.sleep(0.2)
        if not self.running:
            return
        with open(self.tegra_log, 'r', errors='ignore') as f:
            while self.running:
                line = f.readline()
                if not line:
                    time.sleep(0.15)
                    continue
                parsed = parse_tegrastats(line)
                if parsed:
                    with self.lock:
                        self.latest.update(parsed)

    def _poll_procs(self):
        while self.running:
            ps_map = sample_processes()
            with self.lock:
                self.proc_stats = ps_map
                snap = dict(self.latest)
                snap['t_sec'] = round(time.time() - self.start_ts, 2)
                snap['procs'] = ps_map
                self.records.append(snap)
                ram_pct = (snap['ram_used_mb'] / max(1, snap['ram_total_mb'])) * 100.0
                self.hist_cpu.append(snap.get('cpu_avg_pct', 0.0))
                self.hist_ram.append(ram_pct)
                self.hist_pwr.append(snap.get('vdd_in_w', 0.0))
            if self.jsonl_out:
                try:
                    with open(self.jsonl_out, 'a') as jf:
                        jf.write(json.dumps(snap) + '\n')
                except Exception:
                    pass
            time.sleep(1.0)

    def _bar_color(self, pct: float):
        if pct < 55:
            return '#2ea043'
        if pct < 80:
            return '#d29922'
        return '#f85149'

    def _draw_cpu(self, snap):
        c = self.cpu_canvas
        c.delete('all')
        w = max(240, c.winfo_width())
        cores = snap.get('cpu_cores', [(0, 0)] * 6)
        avg = snap.get('cpu_avg_pct', 0.0)
        load1, load5, _ = os.getloadavg()
        self.lbl_cpu_hdr.config(text=f'CPU (6-Core)  Avg: {avg:4.1f}%  Load: {load1:.2f}')

        y = 6
        bar_x0 = 52
        bar_w = w - 155
        for idx, (pct, freq) in enumerate(cores[:6]):
            c.create_text(4, y + 9, text=f'CPU{idx}', fill='#c9d1d9', font=('DejaVu Sans Mono', 9, 'bold'), anchor='w')
            c.create_rectangle(bar_x0, y + 2, bar_x0 + bar_w, y + 16, fill='#0d1117', outline='#30363d')
            fill_w = int(bar_w * min(100, max(0, pct)) / 100.0)
            if fill_w > 0:
                c.create_rectangle(bar_x0, y + 2, bar_x0 + fill_w, y + 16, fill=self._bar_color(pct), outline='')
            c.create_text(bar_x0 + bar_w + 8, y + 9, text=f'{pct:3d}% @{freq:4d}MHz', fill='#e6edf3', font=('DejaVu Sans Mono', 8), anchor='w')
            y += 28

    def _draw_mem_gpu(self, snap):
        c = self.mem_canvas
        c.delete('all')
        w = max(240, c.winfo_width())
        ram_u = snap.get('ram_used_mb', 0)
        ram_t = max(1, snap.get('ram_total_mb', 6833))
        ram_p = 100.0 * ram_u / ram_t
        swp_u = snap.get('swap_used_mb', 0)
        swp_t = max(1, snap.get('swap_total_mb', 3417))
        swp_p = 100.0 * swp_u / swp_t
        gpu_p = snap.get('gpu_pct', 0)
        emc_p = snap.get('emc_pct', 0)

        rows = [
            ('RAM', ram_p, f'{ram_u}/{ram_t}MB ({ram_p:.0f}%)', '#58a6ff'),
            ('SWP', swp_p, f'{swp_u}/{swp_t}MB ({swp_p:.0f}%)', '#a371f7'),
            ('GPU', gpu_p, f'GR3D {gpu_p:3d}% | EMC {emc_p:2d}%', '#3fb950'),
        ]
        y = 6
        bar_x0 = 42
        bar_w = w - 185
        for label, pct, txt, col in rows:
            c.create_text(4, y + 9, text=label, fill='#c9d1d9', font=('DejaVu Sans Mono', 9, 'bold'), anchor='w')
            c.create_rectangle(bar_x0, y + 2, bar_x0 + bar_w, y + 16, fill='#0d1117', outline='#30363d')
            fw = int(bar_w * min(100, max(0, pct)) / 100.0)
            if fw > 0:
                c.create_rectangle(bar_x0, y + 2, bar_x0 + fw, y + 16, fill=col, outline='')
            c.create_text(bar_x0 + bar_w + 8, y + 9, text=txt, fill='#e6edf3', font=('DejaVu Sans Mono', 8), anchor='w')
            y += 30

        # Thermal & Power cards
        y += 6
        c.create_line(4, y, w - 4, y, fill='#30363d')
        y += 12
        ct = snap.get('cpu_temp_c', 0.0)
        gt = snap.get('gpu_temp_c', 0.0)
        th = snap.get('thermal_c', 0.0)
        c.create_text(
            4, y,
            text=f'TEMP : CPU {ct:4.1f}°C | GPU {gt:4.1f}°C | SYS {th:4.1f}°C',
            fill='#ffa657', font=('DejaVu Sans Mono', 8, 'bold'), anchor='w'
        )
        y += 24
        vin = snap.get('vdd_in_w', 0.0)
        vcg = snap.get('vdd_cg_w', 0.0)
        vsoc = snap.get('vdd_soc_w', 0.0)
        c.create_text(
            4, y,
            text=f'POWER: TOTAL {vin:4.2f}W (CPU+GPU {vcg:4.2f}W | SOC {vsoc:4.2f}W)',
            fill='#ff7b72', font=('DejaVu Sans Mono', 8, 'bold'), anchor='w'
        )

    def _draw_chart(self):
        c = self.chart_canvas
        c.delete('all')
        w = max(200, c.winfo_width())
        h = max(140, c.winfo_height())
        pad_l, pad_r, pad_t, pad_b = 30, 8, 22, 14
        pw = w - pad_l - pad_r
        ph = h - pad_t - pad_b

        # Grid lines
        for pct in (0, 25, 50, 75, 100):
            yy = pad_t + ph - int(ph * pct / 100.0)
            c.create_line(pad_l, yy, w - pad_r, yy, fill='#1f2937')
            c.create_text(pad_l - 4, yy, text=f'{pct}', fill='#6e7681', font=('DejaVu Sans Mono', 7), anchor='e')

        # Legend
        c.create_text(pad_l + 2, 10, text='■ CPU%', fill='#58a6ff', font=('DejaVu Sans Mono', 8, 'bold'), anchor='w')
        c.create_text(pad_l + 65, 10, text='■ RAM%', fill='#f2cc60', font=('DejaVu Sans Mono', 8, 'bold'), anchor='w')
        c.create_text(pad_l + 130, 10, text='■ PWR(x5W)', fill='#f778ba', font=('DejaVu Sans Mono', 8, 'bold'), anchor='w')

        def plot_series(vals, scale_max, color):
            pts = []
            n = len(vals)
            for i, v in enumerate(vals):
                xx = pad_l + int(pw * i / max(1, n - 1))
                norm = min(1.0, max(0.0, v / scale_max))
                yy = pad_t + ph - int(ph * norm)
                pts.extend([xx, yy])
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=2, smooth=False)

        plot_series(list(self.hist_cpu), 100.0, '#58a6ff')
        plot_series(list(self.hist_ram), 100.0, '#f2cc60')
        plot_series(list(self.hist_pwr), 20.0, '#f778ba')

    def _draw_procs(self, procs):
        c = self.proc_canvas
        c.delete('all')
        w = max(240, c.winfo_width())
        c.create_text(4, 10, text='PROCESS', fill='#8b949e', font=('DejaVu Sans Mono', 8, 'bold'), anchor='w')
        c.create_text(w - 92, 10, text='CPU%', fill='#8b949e', font=('DejaVu Sans Mono', 8, 'bold'), anchor='e')
        c.create_text(w - 6, 10, text='RAM(MB)', fill='#8b949e', font=('DejaVu Sans Mono', 8, 'bold'), anchor='e')
        c.create_line(4, 20, w - 4, 20, fill='#30363d')

        y = 32
        sorted_p = sorted(procs.items(), key=lambda kv: kv[1][0], reverse=True)
        for name, (cpu, rss) in sorted_p:
            col = '#e6edf3' if cpu > 0.1 or rss > 1.0 else '#6e7681'
            c.create_text(4, y, text=name, fill=col, font=('DejaVu Sans Mono', 9), anchor='w')
            c.create_text(w - 92, y, text=f'{cpu:5.1f}%', fill='#79c0ff' if cpu > 20 else col, font=('DejaVu Sans Mono', 9), anchor='e')
            c.create_text(w - 6, y, text=f'{rss:6.1f}', fill='#f2cc60' if rss > 200 else col, font=('DejaVu Sans Mono', 9), anchor='e')
            y += 22

    def _refresh(self):
        if not self.running:
            self.root.destroy()
            return
        with self.lock:
            snap = dict(self.latest)
            procs = dict(self.proc_stats)
        elapsed = int(time.time() - self.start_ts)
        self.lbl_clock.config(text=f'T+{elapsed // 60:02d}:{elapsed % 60:02d}  ')
        self._draw_cpu(snap)
        self._draw_mem_gpu(snap)
        self._draw_chart()
        self._draw_procs(procs)
        self.root.after(500, self._refresh)

    def _write_summary(self):
        if not self.summary_out or not self.records:
            return
        def stats_of(key):
            vals = [r[key] for r in self.records if key in r and r[key] is not None]
            if not vals:
                return None
            return {'min': round(min(vals), 2), 'avg': round(sum(vals) / len(vals), 2), 'max': round(max(vals), 2)}

        proc_summary = {}
        for label, _ in TARGET_PROCS:
            cpus = [r['procs'][label][0] for r in self.records if 'procs' in r and label in r['procs'] and r['procs'][label][1] > 0]
            rams = [r['procs'][label][1] for r in self.records if 'procs' in r and label in r['procs'] and r['procs'][label][1] > 0]
            if cpus:
                proc_summary[label] = {
                    'cpu_avg_pct': round(sum(cpus) / len(cpus), 1),
                    'cpu_max_pct': round(max(cpus), 1),
                    'ram_avg_mb': round(sum(rams) / len(rams), 1),
                    'ram_max_mb': round(max(rams), 1),
                }

        summary = {
            'samples': len(self.records),
            'duration_sec': round(self.records[-1]['t_sec'], 1),
            'ram_total_mb': self.records[-1].get('ram_total_mb', 6833),
            'cpu_avg_pct': stats_of('cpu_avg_pct'),
            'ram_used_mb': stats_of('ram_used_mb'),
            'swap_used_mb': stats_of('swap_used_mb'),
            'gpu_pct': stats_of('gpu_pct'),
            'emc_pct': stats_of('emc_pct'),
            'cpu_temp_c': stats_of('cpu_temp_c'),
            'gpu_temp_c': stats_of('gpu_temp_c'),
            'vdd_in_w': stats_of('vdd_in_w'),
            'vdd_cg_w': stats_of('vdd_cg_w'),
            'vdd_soc_w': stats_of('vdd_soc_w'),
            'processes': proc_summary,
        }
        with open(self.summary_out, 'w') as sf:
            json.dump(summary, sf, indent=2)

    def _handle_stop(self, signum=None, frame=None):
        self.running = False

    def run(self):
        self.root.after(200, self._refresh)
        try:
            self.root.mainloop()
        finally:
            self.running = False
            self._write_summary()


if __name__ == '__main__':
    tegra_log = sys.argv[1] if len(sys.argv) > 1 else '/tmp/tegrastats.log'
    jsonl_out = sys.argv[2] if len(sys.argv) > 2 else '/home/jetson/ros2_slam_ws/jetson_metrics.jsonl'
    summary_out = sys.argv[3] if len(sys.argv) > 3 else '/home/jetson/ros2_slam_ws/jetson_metrics_summary.json'
    app = JetsonMonitorHUD(tegra_log, jsonl_out, summary_out)
    app.run()
