import React, { useCallback, useEffect, useRef, useState } from 'react';
import { apiRequest, apiUrl, copyToClipboard } from './api.js';
import MappingPage from './pages/MappingPage.jsx';
import NavigationPage from './pages/NavigationPage.jsx';
import FacesPage from './pages/FacesPage.jsx';
import HardwarePage from './pages/HardwarePage.jsx';
import MapCanvas from './components/MapCanvas.jsx';
import MjpegStream from './components/MjpegStream.jsx';

const TABS = [
  { id: 'mapping', hash: '#/mapping', label: '🗺️ 1. 建图 (SLAM)' },
  { id: 'navigation', hash: '#/navigation', label: '🧭 2. 导航巡逻 (避障 · 打招呼)' },
  { id: 'faces', hash: '#/faces', label: '👤 3. 录入人脸 (熟人库)' },
  { id: 'hardware', hash: '#/hardware', label: '🔌 4. 真机检测与接入 (万能嗅探)' },
];

const SIM_BOOT_STAGES = [
  { id: 1, title: '1. 启动 Gazebo 3D' },
  { id: 2, title: '2. 生成机器人与小猫' },
  { id: 3, title: '3. 等待 /scan 与 /odom' },
  { id: 4, title: '4. 就绪' },
];

function computeBootStage(sec, ready = false) {
  if (ready) return 3;
  if (sec < 5) return 0;
  if (sec < 12) return 1;
  return 2;
}

function normalizeCheckStatus(status) {
  const s = String(status || '').toLowerCase();
  if (['ok', 'pass', 'passed', 'green', 'healthy'].includes(s)) return 'ok';
  if (['warn', 'warning', 'yellow', 'degraded'].includes(s)) return 'warn';
  return 'error';
}

function statusBadgeLabel(norm) {
  if (norm === 'ok') return '正常';
  if (norm === 'warn') return '警告';
  return '异常';
}

function parseHashRoute() {
  const raw = (window.location.hash || '').replace(/^#\/?/, '').split('?')[0].trim().toLowerCase();
  if (raw.startsWith('view/')) {
    const viewType = raw.slice(5);
    if (['rviz', 'gazebo', 'camera'].includes(viewType)) {
      return `view/${viewType}`;
    }
  }
  const valid = TABS.find((t) => t.id === raw);
  return valid ? valid.id : 'mapping';
}

export default function App() {
  const [activeTab, setActiveTab] = useState(parseHashRoute);
  const [appState, setAppState] = useState(null);
  const [maps, setMaps] = useState([]);
  const [selectedMap, setSelectedMap] = useState('courtyard_map');
  const [savedMapMeta, setSavedMapMeta] = useState({ width: 280, height: 240, resolution: 0.05, origin: [-7.0, -6.0, 0] });
  const [savedMapUrl, setSavedMapUrl] = useState('');
  const [liveMapUrl, setLiveMapUrl] = useState('');
  const [liveMapMeta, setLiveMapMeta] = useState(null);
  const [disconnected, setDisconnected] = useState(false);
  const [connMode, setConnMode] = useState('connecting'); // 'ws' | 'http' | 'connecting'
  const [simBoot, setSimBoot] = useState({ active: false, label: '', pct: 0, sec: 0, stageIdx: 0, ready: false });
  const [toast, setToast] = useState('');
  const [logModal, setLogModal] = useState({ open: false, target: '', lines: [], meta: '' });
  const [checkupModal, setCheckupModal] = useState({ open: false, loading: false, data: null, error: '' });
  const [zoomView, setZoomView] = useState(null);

  useEffect(() => {
    const onEsc = (e) => {
      if (e.key === 'Escape') {
        setZoomView(null);
        setLogModal((m) => (m.open ? { ...m, open: false } : m));
        setCheckupModal((m) => (m.open ? { ...m, open: false } : m));
      }
    };
    window.addEventListener('keydown', onEsc);
    return () => window.removeEventListener('keydown', onEsc);
  }, []);

  const failCountRef = useRef(0);
  const lastLiveRefreshRef = useRef(0);
  const toastTimerRef = useRef(null);
  const bootTimerRef = useRef(null);
  const bootHideTimerRef = useRef(null);
  const simBootActiveRef = useRef(false);

  const showToast = useCallback((msg) => {
    setToast(msg);
    clearTimeout(toastTimerRef.current);
    toastTimerRef.current = setTimeout(() => setToast(''), 3200);
  }, []);

  // Sync Hash Router (/#/mapping, /#/navigation, /#/faces, /#/hardware)
  useEffect(() => {
    if (!window.location.hash || !window.location.hash.startsWith('#/')) {
      window.location.hash = `#/${parseHashRoute()}`;
    }
    const onHashChange = () => setActiveTab(parseHashRoute());
    window.addEventListener('hashchange', onHashChange);
    return () => window.removeEventListener('hashchange', onHashChange);
  }, []);

  const navigateTab = (tabId) => {
    window.location.hash = `#/${tabId}`;
    setActiveTab(tabId);
  };

  const selectMapObj = useCallback((m) => {
    if (!m) return;
    setSelectedMap(m.name);
    setSavedMapMeta({ width: m.width || 280, height: m.height || 240, resolution: m.resolution || 0.05, origin: m.origin || [-7, -6, 0] });
    setSavedMapUrl(`${m.png_url}?t=${Date.now()}`);
  }, []);

  const refreshMaps = useCallback(async () => {
    const d = await apiRequest('/maps');
    const list = d.maps || [];
    setMaps(list);
    const chosen = list.find((x) => x.name === d.active_map) || list[0];
    if (chosen) selectMapObj(chosen);
  }, [selectMapObj]);

  useEffect(() => {
    refreshMaps();
  }, [refreshMaps]);

  const stopSimBoot = useCallback((immediate = true) => {
    clearInterval(bootTimerRef.current);
    clearTimeout(bootHideTimerRef.current);
    if (immediate) {
      simBootActiveRef.current = false;
      setSimBoot({ active: false, label: '', pct: 0, sec: 0, stageIdx: 0, ready: false });
      return;
    }
    // Briefly show stage 4 ("4. 就绪") before auto-collapsing
    setSimBoot((prev) => (prev.active ? { ...prev, pct: 100, stageIdx: 3, ready: true } : prev));
    bootHideTimerRef.current = setTimeout(() => {
      simBootActiveRef.current = false;
      setSimBoot({ active: false, label: '', pct: 0, sec: 0, stageIdx: 0, ready: false });
    }, 900);
  }, []);

  const startSimBoot = useCallback((label) => {
    clearInterval(bootTimerRef.current);
    clearTimeout(bootHideTimerRef.current);
    const t0 = Date.now();
    simBootActiveRef.current = true;
    setSimBoot({ active: true, label, pct: 6, sec: 0, stageIdx: 0, ready: false });
    bootTimerRef.current = setInterval(() => {
      const sec = Math.floor((Date.now() - t0) / 1000);
      const pct = Math.min(94, Math.round(6 + (sec / 22) * 88));
      const stageIdx = computeBootStage(sec, false);
      setSimBoot((prev) => (prev.active && !prev.ready ? { ...prev, pct, sec, stageIdx } : prev));
    }, 500);
  }, []);

  const applyIncomingState = useCallback((s) => {
    setAppState(s);
    if (failCountRef.current >= 3) {
      setDisconnected(false);
      showToast('已恢复与 Jetson 控制台的连接');
    }
    failCountRef.current = 0;

    // Auto-collapse sim boot banner once /scan is online (or stack stopped / real mode)
    const scanOnline = (s.sensors || []).some((x) => x.id === 'lidar' && x.ok);
    if (simBootActiveRef.current) {
      if (scanOnline) {
        stopSimBoot(false);
      } else if (s.active_stack === 'idle' || s.mode !== 'sim') {
        stopSimBoot(true);
      }
    }

    if (s.active_stack === 'mapping' && s.live_map_meta && Date.now() - lastLiveRefreshRef.current > 800) {
      setLiveMapMeta(s.live_map_meta);
      setLiveMapUrl(`${apiUrl('/map/live.png')}?t=${Date.now()}`);
      lastLiveRefreshRef.current = Date.now();
    }
  }, [showToast, stopSimBoot]);

  // WebSocket-first (/api/v1/ws/state) with automatic 1s HTTP polling fallback + WS reconnect
  useEffect(() => {
    let alive = true;
    let ws = null;
    let httpTimer = null;
    let wsReconnectTimer = null;

    const pollHttpOnce = async () => {
      try {
        const resp = await fetch(apiUrl('/state'));
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        const s = await resp.json();
        if (!alive) return;
        applyIncomingState(s);
      } catch {
        failCountRef.current += 1;
        if (failCountRef.current >= 3 && alive) {
          setDisconnected(true);
        }
      }
    };

    const startHttpFallback = () => {
      if (!alive || httpTimer) return;
      setConnMode('http');
      pollHttpOnce();
      httpTimer = setInterval(pollHttpOnce, 1000);
    };

    const stopHttpFallback = () => {
      if (httpTimer) {
        clearInterval(httpTimer);
        httpTimer = null;
      }
    };

    const scheduleWsReconnect = () => {
      if (!alive || wsReconnectTimer) return;
      wsReconnectTimer = setTimeout(() => {
        wsReconnectTimer = null;
        connectWs();
      }, 3000);
    };

    const connectWs = () => {
      if (!alive) return;
      if (typeof window === 'undefined' || !('WebSocket' in window)) {
        startHttpFallback();
        return;
      }
      const wsProto = window.location.protocol === 'https:' ? 'wss' : 'ws';
      const wsUrl = `${wsProto}://${window.location.host}/api/v1/ws/state`;
      try {
        ws = new WebSocket(wsUrl);
      } catch {
        startHttpFallback();
        scheduleWsReconnect();
        return;
      }

      ws.onopen = () => {
        if (!alive) return;
        stopHttpFallback();
        setConnMode('ws');
      };

      ws.onmessage = (ev) => {
        if (!alive) return;
        try {
          const s = JSON.parse(ev.data);
          applyIncomingState(s);
        } catch {
          // ignore malformed frames
        }
      };

      ws.onerror = () => {
        if (!alive) return;
        startHttpFallback();
      };

      ws.onclose = () => {
        if (!alive) return;
        startHttpFallback();
        scheduleWsReconnect();
      };
    };

    // Fetch once immediately so UI paints without waiting for WS handshake, then establish WS
    pollHttpOnce();
    connectWs();

    return () => {
      alive = false;
      stopHttpFallback();
      clearTimeout(wsReconnectTimer);
      if (ws) {
        ws.onopen = null;
        ws.onmessage = null;
        ws.onerror = null;
        ws.onclose = null;
        try { ws.close(); } catch { /* noop */ }
      }
    };
  }, [applyIncomingState]);

  const setMode = async (mode) => {
    const res = await apiRequest('/mode', 'POST', { mode });
    if (res.ok) {
      showToast(`已切换至：${mode === 'sim' ? '仿真模式 (Gazebo)' : '物理世界 (真机传感器)'}`);
    }
  };

  const stopStack = async () => {
    stopSimBoot(true);
    const res = await apiRequest('/stack/stop', 'POST', {});
    showToast(res.message || '已停止任务栈');
  };

  const openLogs = async (target) => {
    setLogModal({ open: true, target, lines: ['正在加载日志...'], meta: '加载中...' });
    const d = await apiRequest(`/hardware/logs/${encodeURIComponent(target)}?lines=80`);
    const lines = Array.isArray(d.lines) ? d.lines : [d.error || '暂无日志'];
    setLogModal({
      open: true,
      target,
      lines: lines.length ? lines : ['暂无驱动日志输出（请先启动对应硬件驱动）'],
      meta: `${lines.length} 行 · ${new Date().toLocaleTimeString('zh-CN', { hour12: false })}`,
    });
  };

  const runSystemCheckup = async () => {
    setCheckupModal({ open: true, loading: true, data: null, error: '' });
    try {
      const res = await apiRequest('/system/checkup');
      if (res && Array.isArray(res.checks)) {
        setCheckupModal({ open: true, loading: false, data: res, error: '' });
      } else {
        setCheckupModal({
          open: true,
          loading: false,
          data: null,
          error: res?.error || '未能获取系统体检结果，请确认后端服务已启动',
        });
      }
    } catch (err) {
      setCheckupModal({
        open: true,
        loading: false,
        data: null,
        error: String(err?.message || '系统体检请求失败'),
      });
    }
  };

  const copyCheckupReport = async () => {
    const d = checkupModal.data;
    if (!d) return;
    const checks = d.checks || [];
    const lines = [
      '# YardBot 系统体检报告',
      `- 总体状态: ${d.overall || (d.ok ? 'ok' : 'warn')}`,
      `- 检查时间: ${d.timestamp || new Date().toLocaleString('zh-CN', { hour12: false })}`,
      `- 运行模式: ${appState?.mode || 'sim'} · 任务栈: ${appState?.active_stack || 'idle'} · 连接方式: ${connMode.toUpperCase()}`,
      '',
      '## 检查项明细',
      ...checks.map((c, idx) => {
        const norm = normalizeCheckStatus(c.status);
        const icon = norm === 'ok' ? '🟢' : norm === 'warn' ? '🟡' : '🔴';
        const hint = c.fix_hint ? `\n  - 修复建议: ${c.fix_hint}` : '';
        return `${idx + 1}. ${icon} **${c.name}** (\`${c.id || '-'}\`) [${statusBadgeLabel(norm)}]\n  - 详情: ${c.detail || '-'}${hint}`;
      }),
      '',
      '请根据以上 YardBot 系统体检报告，帮我定位异常项并给出一步步修复命令。',
    ];
    const ok = await copyToClipboard(lines.join('\n'));
    showToast(ok ? '已复制体检报告！可直接粘贴给 AI 助手排查' : '复制失败，请手动复制');
  };

  const sys = appState?.sys || {};
  const stackNames = { idle: '待机', mapping: '建图中 (SLAM)', navigation: '导航巡逻中 (Nav2)' };
  const mode = appState?.mode || 'sim';

  // Standalone full-screen viewport routes: /#/view/rviz, /#/view/gazebo, /#/view/camera
  if (activeTab.startsWith('view/')) {
    const vtype = activeTab.slice(5);
    const titles = {
      rviz: '🗺️ RViz 2D 实时建图 / 导航全屏视窗',
      gazebo: '🎮 Gazebo 3D 实时仿真全屏视窗',
      camera: '📷 前置 Camera 实时人脸识别全屏视窗',
    };
    const p = appState?.robot_pose || { x: 0, y: 0, yaw: 0 };
    return (
      <div className="popout-shell">
        <header className="popout-hdr">
          <div style={{ display: 'flex', alignItems: 'center', gap: 12 }}>
            <b>{titles[vtype] || vtype}</b>
            <span className="mono">
              模式: {mode === 'sim' ? '仿真' : '真机'} · 状态: {stackNames[appState?.active_stack] || '待机'} · Pose: ({p.x.toFixed(2)}, {p.y.toFixed(2)}, {(p.yaw * 57.3).toFixed(0)}°)
            </span>
          </div>
          <div className="btn-row" style={{ marginBottom: 0 }}>
            <a className="btn btn-outline btn-sm" href="#/mapping">返回主控制台</a>
          </div>
        </header>
        <div className="popout-body">
          {vtype === 'rviz' && (
            <MapCanvas
              appState={appState}
              savedMapUrl={savedMapUrl}
              savedMapMeta={savedMapMeta}
              liveMapUrl={liveMapUrl}
              liveMapMeta={liveMapMeta}
              showWaypoints={false}
            />
          )}
          {vtype === 'gazebo' && (
            <MjpegStream
              className="popout-img"
              src={apiUrl('/stream/gazebo')}
              alt="Gazebo 3D Fullscreen"
              fallbackText="Gazebo 3D 连续流未就绪（请先在主控制台启动仿真任务）"
            />
          )}
          {vtype === 'camera' && (
            <MjpegStream
              className="popout-img"
              src={apiUrl('/stream/camera')}
              alt="Camera Fullscreen"
              fallbackText="前置摄像头视频流未就绪（请先启动仿真或摄像头驱动）"
            />
          )}
        </div>
      </div>
    );
  }

  const checkupOverallNorm = checkupModal.data
    ? normalizeCheckStatus(checkupModal.data.overall || (checkupModal.data.ok ? 'ok' : 'warn'))
    : 'warn';

  return (
    <div className="app-shell">
      {disconnected && (
        <div className="disconnect-banner">
          <span className="disconnect-dot" />
          <span>与 Jetson 控制台连接中断，正在自动重连...</span>
        </div>
      )}

      <header className="topbar">
        <div className="brand">
          <div className="logo">YB</div>
          <div>
            <h1>YardBot 控制台 <span className="mono" style={{ fontSize: 11, color: '#79c0ff' }}>FastAPI + React</span></h1>
            <p>自主建图 · Nav2 避障导航 · 人脸打招呼 · 万能真机接入</p>
          </div>
        </div>

        <div className="mode-switch">
          <button className={`mode-btn ${mode === 'sim' ? 'active' : ''}`} onClick={() => setMode('sim')}>
            仿真模式 (Gazebo)
          </button>
          <button className={`mode-btn ${mode === 'real' ? 'active' : ''}`} onClick={() => setMode('real')}>
            物理世界 (真机)
          </button>
        </div>

        <div className="topbar-controls">
          <div className="sys-pill">
            <span className={`conn-dot ${connMode}`} title={connMode === 'ws' ? 'WebSocket 实时推送' : 'HTTP 1s 轮询降级'} />
            RAM {sys.ram_used_mb || 0}/{sys.ram_total_mb || 6833}MB | CPU {sys.cpu_temp_c || 0}°C | Load {sys.load1 || 0}
            {' · '}
            <a href="/docs" target="_blank" rel="noreferrer" style={{ color: '#79c0ff', textDecoration: 'none' }}>API Docs</a>
          </div>
          <button className="btn-checkup" onClick={runSystemCheckup}>
            🩺 系统体检
          </button>
        </div>
      </header>

      <section className="sensor-bar">
        {(appState?.sensors || []).map((s) => (
          <div className={`sensor-card ${s.ok ? 'ok' : 'warn'}`} key={s.id}>
            <div className="s-title">
              <span>{s.name}</span>
              <span className={`pill ${s.ok ? 'ok' : 'warn'}`}>{s.ok ? '在线' : '待机/未连接'}</span>
            </div>
            <div className="s-detail">{s.detail}</div>
          </div>
        ))}
      </section>

      <nav className="tabs">
        {TABS.map((t) => (
          <button
            key={t.id}
            className={`tab-btn ${activeTab === t.id ? 'active' : ''}`}
            onClick={() => navigateTab(t.id)}
          >
            {t.label}
          </button>
        ))}
        <div className="tab-spacer" />
        <div className="stack-badge">
          当前状态：{stackNames[appState?.active_stack] || '待机'} · {mode === 'sim' ? '仿真' : '真机'}
        </div>
      </nav>

      {simBoot.active && (
        <div className="sim-boot-banner">
          <div className="sim-boot-top">
            <span>{simBoot.label}</span>
            <span className="mono">
              {simBoot.ready ? '✅ /scan 已上线 · 仿真就绪' : `预计 15~25 秒 · 已等待 ${simBoot.sec}s`}
            </span>
          </div>
          <div className="sim-boot-stages">
            {SIM_BOOT_STAGES.map((st, idx) => {
              const stateCls = simBoot.ready || idx < simBoot.stageIdx
                ? 'done'
                : idx === simBoot.stageIdx
                  ? 'active'
                  : 'pending';
              return (
                <div key={st.id} className={`boot-stage ${stateCls}`}>
                  <span className="boot-stage-dot">
                    {stateCls === 'done' ? '✓' : st.id}
                  </span>
                  <span className="boot-stage-text">{st.title}</span>
                </div>
              );
            })}
          </div>
          <div className="sim-boot-track">
            <div className="sim-boot-bar-fill" style={{ width: `${simBoot.pct}%` }} />
          </div>
        </div>
      )}

      <main className="tab-panel active">
        {activeTab === 'mapping' && (
          <MappingPage
            appState={appState}
            maps={maps}
            savedMapUrl={savedMapUrl}
            savedMapMeta={savedMapMeta}
            liveMapUrl={liveMapUrl}
            liveMapMeta={liveMapMeta}
            onSelectMap={selectMapObj}
            onRefreshMaps={refreshMaps}
            onStartSimBoot={startSimBoot}
            onStopStack={stopStack}
            onZoomView={setZoomView}
            showToast={showToast}
          />
        )}
        {activeTab === 'navigation' && (
          <NavigationPage
            appState={appState}
            maps={maps}
            selectedMap={selectedMap}
            savedMapUrl={savedMapUrl}
            savedMapMeta={savedMapMeta}
            onSelectMapByName={(name) => {
              const found = maps.find((m) => m.name === name);
              if (found) selectMapObj(found);
            }}
            onStartSimBoot={startSimBoot}
            onStopStack={stopStack}
            onZoomView={setZoomView}
            showToast={showToast}
          />
        )}
        {activeTab === 'faces' && <FacesPage showToast={showToast} />}
        {activeTab === 'hardware' && <HardwarePage onOpenLogs={openLogs} showToast={showToast} />}
      </main>

      {checkupModal.open && (
        <div className="modal-overlay" onClick={(e) => { if (e.target === e.currentTarget) setCheckupModal((m) => ({ ...m, open: false })); }}>
          <div className="modal-dialog modal-checkup" role="dialog" aria-modal="true">
            <div className="modal-hdr">
              <div>
                <span>🩺 YardBot 系统一键体检</span>
                {checkupModal.data?.timestamp && (
                  <span className="mono" style={{ marginLeft: 10 }}>{checkupModal.data.timestamp}</span>
                )}
              </div>
              <div className="btn-row" style={{ marginBottom: 0 }}>
                {checkupModal.data && (
                  <button className="btn btn-primary btn-sm" onClick={copyCheckupReport}>
                    📋 复制体检报告给 AI
                  </button>
                )}
                <button className="btn btn-outline btn-sm" onClick={runSystemCheckup} disabled={checkupModal.loading}>
                  重新体检
                </button>
                <button className="btn btn-danger btn-sm" onClick={() => setCheckupModal((m) => ({ ...m, open: false }))}>
                  关闭 (Esc)
                </button>
              </div>
            </div>
            <div className="checkup-body">
              {checkupModal.loading && (
                <div className="checkup-loading">正在执行系统环境、ROS 2、传感器与模型全面体检...</div>
              )}
              {!checkupModal.loading && checkupModal.error && (
                <div className="checkup-summary error">
                  <span className="status-badge error">异常</span>
                  <span>{checkupModal.error}</span>
                </div>
              )}
              {!checkupModal.loading && checkupModal.data && (
                <>
                  <div className={`checkup-summary ${checkupOverallNorm}`}>
                    <span className={`status-badge ${checkupOverallNorm}`}>
                      总体：{statusBadgeLabel(checkupOverallNorm)}
                    </span>
                    <span className="checkup-summary-text">
                      共检查 {(checkupModal.data.checks || []).length} 项 ·
                      正常 {(checkupModal.data.checks || []).filter((c) => normalizeCheckStatus(c.status) === 'ok').length} ·
                      警告 {(checkupModal.data.checks || []).filter((c) => normalizeCheckStatus(c.status) === 'warn').length} ·
                      异常 {(checkupModal.data.checks || []).filter((c) => normalizeCheckStatus(c.status) === 'error').length}
                    </span>
                  </div>
                  <div className="checkup-list">
                    {(checkupModal.data.checks || []).map((item, idx) => {
                      const norm = normalizeCheckStatus(item.status);
                      return (
                        <div key={item.id || idx} className={`checkup-item ${norm}`}>
                          <div className="checkup-item-hdr">
                            <span className="checkup-item-name">{item.name}</span>
                            <span className={`status-badge ${norm}`}>{statusBadgeLabel(norm)}</span>
                          </div>
                          <div className="checkup-item-detail">{item.detail}</div>
                          {item.fix_hint && (
                            <div className="checkup-fix-hint">
                              <b>修复建议：</b>{item.fix_hint}
                            </div>
                          )}
                        </div>
                      );
                    })}
                  </div>
                </>
              )}
            </div>
          </div>
        </div>
      )}

      {logModal.open && (
        <div className="modal-overlay" onClick={(e) => { if (e.target === e.currentTarget) setLogModal({ ...logModal, open: false }); }}>
          <div className="modal-dialog" role="dialog" aria-modal="true">
            <div className="modal-hdr">
              <div>
                <span>{logModal.target} 驱动日志（最新 80 行）</span>
                <span className="mono" style={{ marginLeft: 10 }}>{logModal.meta}</span>
              </div>
              <div className="btn-row" style={{ marginBottom: 0 }}>
                <button className="btn btn-outline btn-sm" onClick={() => openLogs(logModal.target)}>刷新</button>
                <button className="btn btn-danger btn-sm" onClick={() => setLogModal({ ...logModal, open: false })}>关闭</button>
              </div>
            </div>
            <pre className="log-viewer">{logModal.lines.join('\n')}</pre>
          </div>
        </div>
      )}

      {zoomView && (
        <div className="modal-overlay" onClick={(e) => { if (e.target === e.currentTarget) setZoomView(null); }}>
          <div className="modal-dialog modal-zoom" role="dialog" aria-modal="true">
            <div className="modal-hdr">
              <span>
                {zoomView === 'rviz' ? '🗺️ RViz 2D 放大视窗' : zoomView === 'gazebo' ? '🎮 Gazebo 3D 放大视窗' : '📷 前置 Camera 放大视窗'}
              </span>
              <div className="btn-row" style={{ marginBottom: 0 }}>
                <a className="btn btn-outline btn-sm" href={`#/view/${zoomView}`} target="_blank" rel="noreferrer">↗ 新页面打开</a>
                <button className="btn btn-danger btn-sm" onClick={() => setZoomView(null)}>关闭 (Esc)</button>
              </div>
            </div>
            <div className="zoom-body">
              {zoomView === 'rviz' && (
                <MapCanvas
                  appState={appState}
                  savedMapUrl={savedMapUrl}
                  savedMapMeta={savedMapMeta}
                  liveMapUrl={liveMapUrl}
                  liveMapMeta={liveMapMeta}
                  showWaypoints={false}
                />
              )}
              {zoomView === 'gazebo' && (
                <MjpegStream
                  className="popout-img"
                  src={apiUrl('/stream/gazebo')}
                  alt="Gazebo Zoom"
                  fallbackText="Gazebo 3D 连续流未就绪（请先启动仿真任务）"
                />
              )}
              {zoomView === 'camera' && (
                <MjpegStream
                  className="popout-img"
                  src={apiUrl('/stream/camera')}
                  alt="Camera Zoom"
                  fallbackText="前置摄像头视频流未就绪（请先启动仿真或摄像头驱动）"
                />
              )}
            </div>
          </div>
        </div>
      )}

      {toast && <div className="toast">{toast}</div>}
    </div>
  );
}
