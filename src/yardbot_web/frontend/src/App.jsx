import React, { useCallback, useEffect, useRef, useState } from 'react';
import { apiRequest, apiUrl } from './api.js';
import MappingPage from './pages/MappingPage.jsx';
import NavigationPage from './pages/NavigationPage.jsx';
import FacesPage from './pages/FacesPage.jsx';
import HardwarePage from './pages/HardwarePage.jsx';
import MapCanvas from './components/MapCanvas.jsx';

const TABS = [
  { id: 'mapping', hash: '#/mapping', label: '🗺️ 1. 建图 (SLAM)' },
  { id: 'navigation', hash: '#/navigation', label: '🧭 2. 导航巡逻 (避障 · 打招呼)' },
  { id: 'faces', hash: '#/faces', label: '👤 3. 录入人脸 (熟人库)' },
  { id: 'hardware', hash: '#/hardware', label: '🔌 4. 真机检测与接入 (万能嗅探)' },
];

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
  const [simBoot, setSimBoot] = useState({ active: false, label: '', pct: 0, sec: 0 });
  const [toast, setToast] = useState('');
  const [logModal, setLogModal] = useState({ open: false, target: '', lines: [], meta: '' });
  const [zoomView, setZoomView] = useState(null);
  const [zoomTick, setZoomTick] = useState(Date.now());

  useEffect(() => {
    const isMediaZoom = zoomView === 'gazebo' || zoomView === 'camera' || activeTab === 'view/gazebo' || activeTab === 'view/camera';
    if (!isMediaZoom) return;
    const t = setInterval(() => setZoomTick(Date.now()), 650);
    return () => clearInterval(t);
  }, [zoomView, activeTab]);

  useEffect(() => {
    const onEsc = (e) => {
      if (e.key === 'Escape') {
        setZoomView(null);
        setLogModal((m) => (m.open ? { ...m, open: false } : m));
      }
    };
    window.addEventListener('keydown', onEsc);
    return () => window.removeEventListener('keydown', onEsc);
  }, []);

  const failCountRef = useRef(0);
  const lastLiveRefreshRef = useRef(0);
  const toastTimerRef = useRef(null);
  const bootTimerRef = useRef(null);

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

  const startSimBoot = (label) => {
    clearInterval(bootTimerRef.current);
    const t0 = Date.now();
    setSimBoot({ active: true, label, pct: 8, sec: 0 });
    bootTimerRef.current = setInterval(() => {
      const sec = Math.floor((Date.now() - t0) / 1000);
      const pct = Math.min(92, Math.round(8 + (sec / 15) * 84));
      setSimBoot((prev) => (prev.active ? { ...prev, pct, sec } : prev));
    }, 500);
  };

  const stopSimBoot = () => {
    clearInterval(bootTimerRef.current);
    setSimBoot({ active: false, label: '', pct: 0, sec: 0 });
  };

  // Poll /api/v1/state every 1s
  useEffect(() => {
    let alive = true;
    const poll = async () => {
      try {
        const resp = await fetch(apiUrl('/state'));
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        const s = await resp.json();
        if (!alive) return;
        setAppState(s);
        if (failCountRef.current >= 3) {
          setDisconnected(false);
          showToast('已恢复与 Jetson 控制台的连接');
        }
        failCountRef.current = 0;

        // Clear boot banner once /scan is online
        const scanOnline = (s.sensors || []).some((x) => x.id === 'lidar' && x.ok);
        if (scanOnline || s.active_stack === 'idle' || s.mode !== 'sim') {
          stopSimBoot();
        }

        if (s.active_stack === 'mapping' && s.live_map_meta && Date.now() - lastLiveRefreshRef.current > 800) {
          setLiveMapMeta(s.live_map_meta);
          setLiveMapUrl(`${apiUrl('/map/live.png')}?t=${Date.now()}`);
          lastLiveRefreshRef.current = Date.now();
        }
      } catch {
        failCountRef.current += 1;
        if (failCountRef.current >= 3 && alive) {
          setDisconnected(true);
        }
      }
    };
    poll();
    const id = setInterval(poll, 1000);
    return () => { alive = false; clearInterval(id); };
  }, [showToast]);

  const setMode = async (mode) => {
    const res = await apiRequest('/mode', 'POST', { mode });
    if (res.ok) {
      showToast(`已切换至：${mode === 'sim' ? '仿真模式 (Gazebo)' : '物理世界 (真机传感器)'}`);
    }
  };

  const stopStack = async () => {
    stopSimBoot();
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
            <img className="popout-img" src={`${apiUrl('/gazebo/snapshot.jpg')}?t=${zoomTick}`} alt="Gazebo 3D Fullscreen" />
          )}
          {vtype === 'camera' && (
            <img className="popout-img" src={`${apiUrl('/camera/snapshot.jpg')}?t=${zoomTick}`} alt="Camera Fullscreen" />
          )}
        </div>
      </div>
    );
  }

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

        <div className="sys-pill">
          RAM {sys.ram_used_mb || 0}/{sys.ram_total_mb || 6833}MB | CPU {sys.cpu_temp_c || 0}°C | Load {sys.load1 || 0}
          {' · '}
          <a href="/docs" target="_blank" rel="noreferrer" style={{ color: '#79c0ff', textDecoration: 'none' }}>API Docs</a>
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
            <span className="mono">预计 8~15 秒 · 已等待 {simBoot.sec}s</span>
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
                <img className="popout-img" src={`${apiUrl('/gazebo/snapshot.jpg')}?t=${zoomTick}`} alt="Gazebo Zoom" />
              )}
              {zoomView === 'camera' && (
                <img className="popout-img" src={`${apiUrl('/camera/snapshot.jpg')}?t=${zoomTick}`} alt="Camera Zoom" />
              )}
            </div>
          </div>
        </div>
      )}

      {toast && <div className="toast">{toast}</div>}
    </div>
  );
}
