import React, { useEffect, useState } from 'react';
import MapCanvas from '../components/MapCanvas.jsx';
import MjpegStream from '../components/MjpegStream.jsx';
import { apiRequest, apiUrl } from '../api.js';

const PRESET_ROUTE = [
  { x: 3.1, y: -3.2, yaw: 1.57, name: '东南院角(绕箱)', pause: 1.5 },
  { x: 2.3, y: 1.2, yaw: 0.20, name: '老王问候点', pause: 3.5 },
  { x: -2.0, y: 1.5, yaw: 3.14, name: '西北访客点', pause: 3.0 },
  { x: -3.0, y: -3.2, yaw: 0.0, name: '西南归位点', pause: 1.5 },
  { x: 0.0, y: -3.4, yaw: 0.0, name: '返回南门', pause: 1.0 },
];

export default function NavigationPage({
  appState,
  maps,
  selectedMap,
  savedMapUrl,
  savedMapMeta,
  onSelectMapByName,
  onStartSimBoot,
  onStopStack,
  onZoomView,
  showToast,
}) {
  const [waypoints, setWaypoints] = useState(PRESET_ROUTE);
  const [savedRoutes, setSavedRoutes] = useState([]);
  const [routeName, setRouteName] = useState('');
  const [selectedRouteIdx, setSelectedRouteIdx] = useState('');
  const [loopPatrol, setLoopPatrol] = useState(false);
  const [greetEnabled, setGreetEnabled] = useState(true);
  const [ttsEnabled, setTtsEnabled] = useState(true);
  const [ttsTesting, setTtsTesting] = useState(false);
  const [threshold, setThreshold] = useState(0.45);
  const [plannerId, setPlannerId] = useState('GridBased');
  const [controllerId, setControllerId] = useState('FollowPath');

  // Stranger Webhook & Scheduled Patrol config (/api/v1/alerts/config)
  const [alertsOpen, setAlertsOpen] = useState(false);
  const [webhookEnabled, setWebhookEnabled] = useState(false);
  const [webhookUrl, setWebhookUrl] = useState('');
  const [scheduleEnabled, setScheduleEnabled] = useState(false);
  const [scheduleIntervalMin, setScheduleIntervalMin] = useState(30);
  const [savingAlerts, setSavingAlerts] = useState(false);

  // Event Snapshot Evidence Gallery (/api/v1/events/snapshots)
  const [snapshots, setSnapshots] = useState([]);
  const [loadingSnapshots, setLoadingSnapshots] = useState(false);
  const [clearingSnapshots, setClearingSnapshots] = useState(false);
  const [lightboxSnap, setLightboxSnap] = useState(null);

  const loadRoutes = async () => {
    const d = await apiRequest('/routes');
    setSavedRoutes(d.routes || []);
  };

  const loadSnapshots = async (quiet = true) => {
    setLoadingSnapshots(true);
    try {
      const d = await apiRequest('/events/snapshots');
      if (d && d.ok !== false) {
        setSnapshots(d.snapshots || []);
        if (!quiet) showToast(`已刷新抓拍相册（共 ${(d.snapshots || []).length} 张）`);
      } else if (!quiet) {
        showToast(d?.error || '刷新抓拍相册失败');
      }
    } finally {
      setLoadingSnapshots(false);
    }
  };

  const clearSnapshots = async () => {
    setClearingSnapshots(true);
    try {
      const res = await apiRequest('/events/snapshots', 'DELETE');
      if (res.ok === false) {
        showToast(res.error || '清空抓拍相册失败');
      } else {
        setSnapshots([]);
        setLightboxSnap(null);
        showToast(res.message || '已清空抓拍留证相册');
      }
    } finally {
      setClearingSnapshots(false);
    }
  };

  const resolveSnapshotUrl = (snap) => {
    const url = snap?.image_url || '';
    if (!url) return '';
    if (url.startsWith('http://') || url.startsWith('https://') || url.startsWith('/api/')) {
      return url;
    }
    return apiUrl(url.startsWith('/') ? url : `/${url}`);
  };

  const getSnapshotBadge = (snap) => {
    const t = String(snap?.type || '').toLowerCase();
    const lvl = String(snap?.level || '').toLowerCase();
    if (t.includes('stranger') || t.includes('alert') || t.includes('warn') || lvl === 'warn' || lvl === 'error') {
      return { cls: 'stranger', label: '陌生人警戒' };
    }
    if (t.includes('greet') || t.includes('familiar') || t.includes('known') || lvl === 'success') {
      return { cls: 'greet', label: snap?.name ? `熟人 · ${snap.name}` : '熟人打招呼' };
    }
    return { cls: 'info', label: snap?.type || '巡逻抓拍' };
  };

  const loadAlertsConfig = async () => {
    const d = await apiRequest('/alerts/config');
    if (d && d.ok !== false) {
      const cfg = d.config || d;
      if (typeof cfg.webhook_enabled === 'boolean') setWebhookEnabled(cfg.webhook_enabled);
      if (typeof cfg.webhook_url === 'string') setWebhookUrl(cfg.webhook_url);
      if (typeof cfg.schedule_enabled === 'boolean') setScheduleEnabled(cfg.schedule_enabled);
      if (cfg.schedule_interval_min != null) {
        const val = Number(cfg.schedule_interval_min);
        if (!Number.isNaN(val) && val > 0) setScheduleIntervalMin(val);
      }
    }
  };

  useEffect(() => {
    loadRoutes();
    loadAlertsConfig();
    loadSnapshots(true);
  }, []);

  const handleAddWaypoint = (wx, wy) => {
    setWaypoints((prev) => {
      let yaw = 0.0;
      if (prev.length > 0) {
        const last = prev[prev.length - 1];
        yaw = Number(Math.atan2(wy - last.y, wx - last.x).toFixed(2));
      }
      return [...prev, { x: wx, y: wy, yaw, name: `自定义航点 ${prev.length + 1}`, pause: 1.5 }];
    });
  };

  const handleRemoveWaypoint = (idx) => {
    setWaypoints((prev) => prev.filter((_, i) => i !== idx));
  };

  const startNav = async () => {
    if (appState?.mode === 'sim') onStartSimBoot('正在启动仿真导航（Gazebo + Nav2 + 人脸识别）...');
    const res = await apiRequest('/nav/start', 'POST', { map: selectedMap });
    showToast(res.message || '导航系统已启动');
  };

  const startPatrol = async () => {
    if (!waypoints.length) {
      showToast('请先在地图上点击添加至少 1 个巡逻航点');
      return;
    }
    if (appState?.mode === 'sim' && appState?.active_stack !== 'navigation') {
      onStartSimBoot('正在自动启动仿真导航（Gazebo 3D + Nav2）并开始巡逻...');
    }
    const res = await apiRequest('/nav/patrol', 'POST', {
      map: selectedMap,
      waypoints,
      loop: loopPatrol,
      greet_enabled: greetEnabled,
      tts_enabled: ttsEnabled,
      match_threshold: threshold,
      planner_id: plannerId,
      controller_id: controllerId,
    });
    showToast(res.message || '已开始巡逻');
  };

  const changeAlgo = async (nextPlanner, nextController) => {
    setPlannerId(nextPlanner);
    setControllerId(nextController);
    const res = await apiRequest('/nav/algo', 'POST', { planner_id: nextPlanner, controller_id: nextController });
    if (res.ok) showToast(`已切换导航算法：${nextPlanner} + ${nextController}`);
  };

  const stopPatrol = async () => {
    const res = await apiRequest('/nav/stop', 'POST', {});
    showToast(res.message || '已急停');
  };

  const saveCurrentRoute = async () => {
    if (!waypoints.length) {
      showToast('请先划定至少 1 个航点');
      return;
    }
    const name = (routeName || '').trim() || `院子路线 ${new Date().toLocaleTimeString('zh-CN', { hour12: false })}`;
    const next = [...savedRoutes.filter((r) => r.name !== name), { name, waypoints }];
    const res = await apiRequest('/routes/save', 'POST', { routes: next });
    if (res.ok) {
      setSavedRoutes(next);
      setRouteName('');
      showToast(`已保存路线「${name}」（${waypoints.length} 个航点）`);
    }
  };

  const loadSelectedRoute = () => {
    const idx = Number(selectedRouteIdx);
    if (Number.isNaN(idx) || !savedRoutes[idx]) {
      showToast('请先选择一条已保存的路线');
      return;
    }
    setWaypoints(savedRoutes[idx].waypoints || []);
    showToast(`已载入路线「${savedRoutes[idx].name}」`);
  };

  const updateFaceConfig = async (nextGreet, nextTts, nextThresh) => {
    setGreetEnabled(nextGreet);
    setTtsEnabled(nextTts);
    setThreshold(nextThresh);
    await apiRequest('/faces/config', 'POST', {
      greet_enabled: nextGreet,
      tts_enabled: nextTts,
      match_threshold: nextThresh,
    });
  };

  const testTtsGreeting = async () => {
    setTtsTesting(true);
    try {
      const res = await apiRequest('/tts/test', 'POST', {
        text: '你好，欢迎回家！我是 YardBot 智能庭院巡逻机器人。',
      });
      if (res.ok === false) {
        showToast(res.error || '语音试听失败，请检查音频设备');
      } else {
        showToast(res.message || '🔊 正在播放语音打招呼试听...');
      }
    } finally {
      setTtsTesting(false);
    }
  };

  const saveAlertsConfig = async () => {
    setSavingAlerts(true);
    try {
      const interval = Math.max(1, Math.min(1440, Number(scheduleIntervalMin) || 30));
      setScheduleIntervalMin(interval);
      const res = await apiRequest('/alerts/config', 'POST', {
        webhook_enabled: webhookEnabled,
        webhook_url: webhookUrl.trim(),
        schedule_enabled: scheduleEnabled,
        schedule_interval_min: interval,
      });
      if (res.ok === false) {
        showToast(res.error || '保存告警与定时配置失败');
      } else {
        showToast(res.message || '已保存陌生人 Webhook 与定时巡逻配置');
      }
    } finally {
      setSavingAlerts(false);
    }
  };

  return (
    <div className="grid-main">
      <div className="panel map-panel">
        <div className="panel-hdr">
          <span>在地图上点击划定巡逻路线（Nav2 自动避障 + 遇熟人打招呼）</span>
          <div className="view-actions">
            <span className="mono">状态：{appState?.patrol_status || '空闲'}</span>
            <button className="btn-sm" onClick={() => onZoomView?.('rviz')}>🔍 放大</button>
            <a className="btn-sm link-btn" href="#/view/rviz" target="_blank" rel="noreferrer">↗ 新页</a>
          </div>
        </div>
        <div className="canvas-wrap">
          <MapCanvas
            appState={appState}
            savedMapUrl={savedMapUrl}
            savedMapMeta={savedMapMeta}
            showWaypoints={true}
            waypoints={waypoints}
            onAddWaypoint={handleAddWaypoint}
          />
        </div>
        <div className="legend">
          <span><i className="dot blue" /> 划定巡逻航点（点击地图添加）</span>
          <span><i className="dot yellow" /> Nav2 实时绕障规划 (/plan)</span>
          <span><i className="dot green" /> 实际行进轨迹</span>
          <span><i className="dot red" /> 实时避障雷达 (/scan)</span>
          <span><i className="dot orange" /> 走来走去的仿真猫</span>
        </div>

        <div className={`live-feeds-strip ${(appState?.mode || 'sim') === 'sim' ? 'sim-two' : 'real-one'}`}>
          {(appState?.mode || 'sim') === 'sim' && (
            <div className="feed-card">
              <div className="feed-hdr">
                <span>🎮 Gazebo 3D 实时仿真视窗</span>
                <div className="view-actions">
                  <button className="btn-sm" onClick={() => onZoomView?.('gazebo')}>🔍 放大</button>
                  <a className="btn-sm link-btn" href="#/view/gazebo" target="_blank" rel="noreferrer">↗ 新页</a>
                </div>
              </div>
              <MjpegStream
                className="feed-img"
                src={apiUrl('/stream/gazebo')}
                alt="Gazebo 3D View"
                onClick={() => onZoomView?.('gazebo')}
                style={{ cursor: 'zoom-in' }}
                fallbackText="Gazebo 3D 连续流未就绪（请先启动仿真导航）"
              />
            </div>
          )}
          <div className="feed-card">
            <div className="feed-hdr">
              <span>📷 前置 Camera · 实时人脸识别</span>
              <div className="view-actions">
                <button className="btn-sm" onClick={() => onZoomView?.('camera')}>🔍 放大</button>
                <a className="btn-sm link-btn" href="#/view/camera" target="_blank" rel="noreferrer">↗ 新页</a>
              </div>
            </div>
            <MjpegStream
              className="feed-img"
              src={apiUrl('/stream/camera')}
              alt="Robot Camera"
              onClick={() => onZoomView?.('camera')}
              style={{ cursor: 'zoom-in' }}
              fallbackText="前置摄像头视频流未就绪（请先启动仿真或摄像头驱动）"
            />
          </div>
        </div>
      </div>

      <div className="side-col">
        <div className="panel">
          <div className="panel-hdr"><span>1. 启动导航引擎 &amp; 切换算法（Nav2）</span></div>
          <div className="form-row">
            <select value={selectedMap} onChange={(e) => onSelectMapByName(e.target.value)}>
              {maps.map((m) => <option key={m.name} value={m.name}>{m.name}</option>)}
            </select>
            <button className="btn btn-primary" onClick={startNav}>启动导航</button>
          </div>
          <div className="algo-grid">
            <div>
              <label className="mono">全局规划算法</label>
              <select value={plannerId} onChange={(e) => changeAlgo(e.target.value, controllerId)}>
                {(appState?.nav_algorithms?.planners || [
                  { id: 'GridBased', name: 'NavFn A*（启发式快速 · 默认）' },
                  { id: 'Dijkstra', name: 'NavFn Dijkstra（全局最优）' },
                ]).map((p) => <option key={p.id} value={p.id}>{p.name}</option>)}
              </select>
            </div>
            <div>
              <label className="mono">局部避障算法</label>
              <select value={controllerId} onChange={(e) => changeAlgo(plannerId, e.target.value)}>
                {(appState?.nav_algorithms?.controllers || [
                  { id: 'FollowPath', name: 'DWB 动态窗口（强避障 · 默认）' },
                  { id: 'RPP', name: 'Regulated Pure Pursuit（纯追踪平滑）' },
                ]).map((c) => <option key={c.id} value={c.id}>{c.name}</option>)}
              </select>
            </div>
          </div>
          <button className="btn btn-outline full-w" onClick={onStopStack}>停止导航栈</button>
        </div>

        <div className="panel">
          <div className="panel-hdr">
            <span>2. 路线规划与巡逻控制</span>
            <span className="mono">航点: {waypoints.length}</span>
          </div>
          <div className="btn-row">
            <button className="btn btn-outline" onClick={() => setWaypoints(PRESET_ROUTE)}>载入默认院子闭环</button>
            <button className="btn btn-outline" onClick={() => setWaypoints((w) => w.slice(0, -1))}>撤销上一点</button>
            <button className="btn btn-outline" onClick={() => setWaypoints([])}>清空</button>
          </div>

          <div className="waypoint-list">
            {waypoints.length > 0 ? waypoints.map((wp, idx) => (
              <div className="waypoint-item" key={`${idx}-${wp.x}-${wp.y}`}>
                <span className="waypoint-idx">#{idx + 1}</span>
                <span className="waypoint-name" title={wp.name || `航点 ${idx + 1}`}>
                  {wp.name || `航点 ${idx + 1}`}
                </span>
                <span className="mono waypoint-coord">
                  ({Number(wp.x).toFixed(2)}, {Number(wp.y).toFixed(2)})
                </span>
                <button
                  type="button"
                  className="waypoint-del"
                  title={`删除航点 #${idx + 1}`}
                  aria-label={`删除航点 #${idx + 1}`}
                  onClick={() => handleRemoveWaypoint(idx)}
                >
                  ×
                </button>
              </div>
            )) : (
              <div className="mono waypoint-empty">暂无航点，请在左侧地图上点击添加</div>
            )}
          </div>

          <div className="route-persist">
            <div className="form-row" style={{ marginBottom: 6 }}>
              <input type="text" value={routeName} onChange={(e) => setRouteName(e.target.value)} placeholder="路线名称（如：夜间院子巡逻）" />
              <button className="btn btn-outline btn-sm" onClick={saveCurrentRoute}>保存当前路线</button>
            </div>
            <div className="form-row" style={{ marginBottom: 0 }}>
              <select value={selectedRouteIdx} onChange={(e) => setSelectedRouteIdx(e.target.value)}>
                <option value="">-- 选择已保存路线 ({savedRoutes.length}) --</option>
                {savedRoutes.map((r, i) => (
                  <option key={r.name} value={i}>{r.name} ({(r.waypoints || []).length} 点)</option>
                ))}
              </select>
              <button className="btn btn-outline btn-sm" onClick={loadSelectedRoute}>载入路线</button>
            </div>
          </div>

          <label className="chk">
            <input type="checkbox" checked={loopPatrol} onChange={(e) => setLoopPatrol(e.target.checked)} />
            循环巡逻
          </label>
          <label className="chk">
            <input
              type="checkbox"
              checked={greetEnabled}
              onChange={(e) => updateFaceConfig(e.target.checked, ttsEnabled, threshold)}
            />
            遇到熟人自动打招呼
          </label>
          <div className="tts-row">
            <label className="chk" style={{ marginBottom: 0 }}>
              <input
                type="checkbox"
                checked={ttsEnabled}
                onChange={(e) => updateFaceConfig(greetEnabled, e.target.checked, threshold)}
              />
              🔊 语音播报打招呼
            </label>
            <button
              type="button"
              className="btn-sm"
              onClick={testTtsGreeting}
              disabled={ttsTesting}
            >
              {ttsTesting ? '播报中...' : '试听'}
            </button>
          </div>
          <div className="form-row" style={{ marginBottom: 6 }}>
            <span className="mono" style={{ whiteSpace: 'nowrap' }}>🧠 人脸算法</span>
            <select
              value={appState?.face_algorithm || 'yunet_arcface'}
              onChange={async (e) => {
                const res = await apiRequest('/faces/config', 'POST', { algorithm: e.target.value });
                if (res.ok) {
                  if (typeof res.threshold === 'number') setThreshold(res.threshold);
                  showToast(res.message || '已切换人脸比对算法');
                } else {
                  showToast(res.error || '切换失败');
                }
              }}
            >
              {(appState?.face_algorithms?.length ? appState.face_algorithms : [
                { id: 'yunet_arcface', name: 'InsightFace ArcFace (512-D ONNX · 超高精度)', available: true },
                { id: 'yunet_sface', name: 'OpenCV SFace ONNX (128-D 余弦)', available: true },
                { id: 'yunet_sface_l2', name: 'OpenCV SFace ONNX (128-D L2 严格)', available: true },
                { id: 'haar_hog', name: 'Haar + CLAHE/HOG (零模型极速)', available: true },
              ]).map((a) => (
                <option key={a.id} value={a.id} disabled={!a.available}>
                  {a.name}{a.available ? '' : ' (未装模型)'}
                </option>
              ))}
            </select>
          </div>
          <div className="range-row">
            <span>比对阈值：<b>{Math.round(threshold * 100)}%</b></span>
            <input
              type="range" min="0.30" max="0.90" step="0.02"
              value={threshold}
              onChange={(e) => updateFaceConfig(greetEnabled, ttsEnabled, Number(e.target.value))}
            />
          </div>
          <div className="btn-row">
            <button className="btn btn-success" onClick={startPatrol}>开始巡逻</button>
            <button className="btn btn-danger" onClick={stopPatrol}>急停</button>
          </div>

          <div className="alerts-collapse">
            <button
              type="button"
              className="alerts-toggle"
              onClick={() => setAlertsOpen((v) => !v)}
              aria-expanded={alertsOpen}
            >
              <span>🔔 陌生人 Webhook 推送 &amp; 定时巡逻</span>
              <span className="alerts-summary-pills">
                <span className={`mini-pill ${webhookEnabled ? 'on' : ''}`}>
                  Webhook {webhookEnabled ? '开' : '关'}
                </span>
                <span className={`mini-pill ${scheduleEnabled ? 'on' : ''}`}>
                  {scheduleEnabled ? `每 ${scheduleIntervalMin}m` : '定时关'}
                </span>
                <span className="mono">{alertsOpen ? '▲' : '▼'}</span>
              </span>
            </button>
            {alertsOpen && (
              <div className="alerts-body">
                <label className="chk" style={{ marginBottom: 6 }}>
                  <input
                    type="checkbox"
                    checked={webhookEnabled}
                    onChange={(e) => setWebhookEnabled(e.target.checked)}
                  />
                  启用陌生人告警 Webhook（钉钉 / 飞书 / 企微）
                </label>
                <div className="form-row" style={{ marginBottom: 8 }}>
                  <input
                    type="text"
                    value={webhookUrl}
                    onChange={(e) => setWebhookUrl(e.target.value)}
                    placeholder="https://oapi.dingtalk.com/robot/send?access_token=..."
                  />
                </div>
                <div className="alerts-schedule-row">
                  <label className="chk" style={{ marginBottom: 0 }}>
                    <input
                      type="checkbox"
                      checked={scheduleEnabled}
                      onChange={(e) => setScheduleEnabled(e.target.checked)}
                    />
                    启用定时自动巡逻
                  </label>
                  <div className="interval-input-wrap">
                    <span className="mono">间隔</span>
                    <input
                      type="number"
                      min="1"
                      max="1440"
                      value={scheduleIntervalMin}
                      onChange={(e) => setScheduleIntervalMin(Number(e.target.value) || 1)}
                    />
                    <span className="mono">分钟</span>
                  </div>
                </div>
                <button
                  type="button"
                  className="btn btn-primary btn-sm full-w"
                  onClick={saveAlertsConfig}
                  disabled={savingAlerts}
                >
                  {savingAlerts ? '保存中...' : '保存 Webhook 与定时配置'}
                </button>
              </div>
            )}
          </div>
        </div>

        <div className="panel">
          <div className="panel-hdr"><span>巡逻与打招呼事件日志</span></div>
          <div className="event-log">
            {(appState?.events || []).map((ev, i) => (
              <div key={i} className={`evt-item ${ev.level || 'info'}`}>
                <b>[{ev.time || ''}]</b> {ev.message}
              </div>
            ))}
          </div>
        </div>

        <div className="panel">
          <div className="panel-hdr">
            <span>📸 抓拍留证相册（熟人打招呼 / 陌生人警戒）</span>
            <div className="view-actions">
              <button
                type="button"
                className="btn-sm"
                onClick={() => loadSnapshots(false)}
                disabled={loadingSnapshots}
              >
                {loadingSnapshots ? '刷新中...' : '刷新'}
              </button>
              <button
                type="button"
                className="btn-sm btn-sm-danger"
                onClick={clearSnapshots}
                disabled={clearingSnapshots || snapshots.length === 0}
              >
                {clearingSnapshots ? '清空中...' : '清空'}
              </button>
            </div>
          </div>
          {snapshots.length > 0 ? (
            <div className="snapshot-grid">
              {snapshots.map((snap, i) => {
                const badge = getSnapshotBadge(snap);
                const imgUrl = resolveSnapshotUrl(snap);
                return (
                  <div
                    key={snap.id || snap.file || i}
                    className={`snapshot-card ${badge.cls}`}
                    onClick={() => setLightboxSnap(snap)}
                    role="button"
                    tabIndex={0}
                    onKeyDown={(e) => { if (e.key === 'Enter' || e.key === ' ') setLightboxSnap(snap); }}
                  >
                    <div className="snapshot-thumb-wrap">
                      <img className="snapshot-thumb" src={imgUrl} alt={snap.message || badge.label} loading="lazy" />
                      <span className={`snapshot-badge ${badge.cls}`}>{badge.label}</span>
                    </div>
                    <div className="snapshot-meta">
                      <div className="snapshot-time mono">
                        {snap.time || ''}
                        {snap.similarity != null && (
                          <span> · {snap.similarity <= 1 ? `${Math.round(snap.similarity * 100)}%` : `${Math.round(snap.similarity)}%`}</span>
                        )}
                      </div>
                      <div className="snapshot-msg" title={snap.message || ''}>
                        {snap.message || snap.name || '巡逻抓拍留证'}
                      </div>
                    </div>
                  </div>
                );
              })}
            </div>
          ) : (
            <div className="mono snapshot-empty">
              暂无抓拍留证（巡逻中遇到熟人打招呼或陌生人警戒时自动抓拍存档）
            </div>
          )}
        </div>
      </div>

      {lightboxSnap && (
        <div className="modal-overlay" onClick={() => setLightboxSnap(null)}>
          <div className="modal-dialog modal-snapshot" onClick={(e) => e.stopPropagation()}>
            <div className="modal-hdr">
              <div className="view-actions">
                <span>📸 抓拍留证大图</span>
                <span className={`snapshot-badge ${getSnapshotBadge(lightboxSnap).cls}`}>
                  {getSnapshotBadge(lightboxSnap).label}
                </span>
                <span className="mono">{lightboxSnap.time || ''}</span>
              </div>
              <button type="button" className="btn-sm" onClick={() => setLightboxSnap(null)}>✕ 关闭</button>
            </div>
            <div className="snapshot-modal-body">
              <img
                className="snapshot-full-img"
                src={resolveSnapshotUrl(lightboxSnap)}
                alt={lightboxSnap.message || '抓拍大图'}
              />
              <div className="snapshot-modal-caption">
                <div><b>{lightboxSnap.message || lightboxSnap.name || '抓拍留证'}</b></div>
                <div className="mono">
                  {lightboxSnap.name ? `对象: ${lightboxSnap.name} · ` : ''}
                  {lightboxSnap.similarity != null
                    ? `相似度: ${lightboxSnap.similarity <= 1 ? `${Math.round(lightboxSnap.similarity * 100)}%` : `${Math.round(lightboxSnap.similarity)}%`} · `
                    : ''}
                  {lightboxSnap.file || ''}
                </div>
              </div>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}
