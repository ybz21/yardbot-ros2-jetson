import React, { useEffect, useState } from 'react';
import MapCanvas from '../components/MapCanvas.jsx';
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
  const [threshold, setThreshold] = useState(0.45);
  const [plannerId, setPlannerId] = useState('GridBased');
  const [controllerId, setControllerId] = useState('FollowPath');
  const [camTick, setCamTick] = useState(Date.now());

  const loadRoutes = async () => {
    const d = await apiRequest('/routes');
    setSavedRoutes(d.routes || []);
  };

  useEffect(() => {
    loadRoutes();
    const timer = setInterval(() => setCamTick(Date.now()), 700);
    return () => clearInterval(timer);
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

  const updateFaceConfig = async (nextGreet, nextThresh) => {
    setGreetEnabled(nextGreet);
    setThreshold(nextThresh);
    await apiRequest('/faces/config', 'POST', { greet_enabled: nextGreet, match_threshold: nextThresh });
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
              <img className="feed-img" src={`${apiUrl('/gazebo/snapshot.jpg')}?t=${camTick}`} alt="Gazebo 3D View" onClick={() => onZoomView?.('gazebo')} style={{ cursor: 'zoom-in' }} />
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
            <img className="feed-img" src={`${apiUrl('/camera/snapshot.jpg')}?t=${camTick}`} alt="Robot Camera" onClick={() => onZoomView?.('camera')} style={{ cursor: 'zoom-in' }} />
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
            <input type="checkbox" checked={greetEnabled} onChange={(e) => updateFaceConfig(e.target.checked, threshold)} />
            遇到熟人自动打招呼
          </label>
          <div className="range-row">
            <span>比对阈值（{appState?.face_backend || 'YuNet+SFace'}）：<b>{Math.round(threshold * 100)}%</b></span>
            <input
              type="range" min="0.30" max="0.90" step="0.02"
              value={threshold}
              onChange={(e) => updateFaceConfig(greetEnabled, Number(e.target.value))}
            />
          </div>
          <div className="btn-row">
            <button className="btn btn-success" onClick={startPatrol}>开始巡逻</button>
            <button className="btn btn-danger" onClick={stopPatrol}>急停</button>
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
      </div>
    </div>
  );
}
