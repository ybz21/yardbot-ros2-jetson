import React, { useEffect, useState } from 'react';
import MapCanvas from '../components/MapCanvas.jsx';
import MjpegStream from '../components/MjpegStream.jsx';
import { apiRequest, apiUrl } from '../api.js';

export default function MappingPage({
  appState,
  maps,
  savedMapUrl,
  savedMapMeta,
  liveMapUrl,
  liveMapMeta,
  onSelectMap,
  onRefreshMaps,
  onStartSimBoot,
  onStopStack,
  onZoomView,
  showToast,
}) {
  const [autoDrive, setAutoDrive] = useState(true);
  const [saveName, setSaveName] = useState('courtyard_custom');
  const [keyHint, setKeyHint] = useState('键盘: W/A/S/D · Space 急停');
  const [deletingMap, setDeletingMap] = useState(null);

  const sendTeleop = (vx, wz) => apiRequest('/teleop', 'POST', { vx, wz });

  useEffect(() => {
    const KEY_MAP = {
      w: { vx: 0.45, wz: 0, label: 'W 前进' },
      s: { vx: -0.35, wz: 0, label: 'S 后退' },
      a: { vx: 0, wz: 0.9, label: 'A 左转' },
      d: { vx: 0, wz: -0.9, label: 'D 右转' },
    };
    const isEditable = (el) => {
      if (!el) return false;
      const tag = (el.tagName || '').toUpperCase();
      return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || !!el.isContentEditable;
    };
    const onKeyDown = (e) => {
      if (isEditable(e.target) || e.ctrlKey || e.metaKey || e.altKey) return;
      if (e.code === 'Space' || e.key === ' ') {
        e.preventDefault();
        sendTeleop(0, 0);
        setKeyHint('键盘遥控: Space 急停');
        return;
      }
      const cmd = KEY_MAP[(e.key || '').toLowerCase()];
      if (!cmd) return;
      e.preventDefault();
      sendTeleop(cmd.vx, cmd.wz);
      setKeyHint(`键盘遥控: ${cmd.label}`);
    };
    const onKeyUp = (e) => {
      if (!KEY_MAP[(e.key || '').toLowerCase()]) return;
      sendTeleop(0, 0);
      setKeyHint('键盘: W/A/S/D · Space 急停');
    };
    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
    };
  }, []);

  const startMapping = async () => {
    if (appState?.mode === 'sim') onStartSimBoot('正在启动仿真建图（Gazebo + slam_toolbox）...');
    const res = await apiRequest('/mapping/start', 'POST', { auto_drive: autoDrive });
    showToast(res.message || '建图已启动');
  };

  const saveMap = async () => {
    const res = await apiRequest('/mapping/save', 'POST', { name: saveName || 'courtyard_custom' });
    showToast(res.message || '保存完成');
    onRefreshMaps();
  };

  const deleteMap = async (name) => {
    setDeletingMap(name);
    try {
      const res = await apiRequest(`/maps/${encodeURIComponent(name)}`, 'DELETE');
      if (res.ok === false) {
        showToast(res.error || `删除地图「${name}」失败`);
      } else {
        showToast(res.message || `已删除地图「${name}」`);
        onRefreshMaps?.();
      }
    } finally {
      setDeletingMap(null);
    }
  };

  const p = appState?.robot_pose || { x: 0, y: 0, yaw: 0 };
  const ms = appState?.map_stats || { updates: 0, width: 0, height: 0, explored_m2: 0, occupied_cells: 0 };
  const isMapping = appState?.active_stack === 'mapping';

  return (
    <div className="grid-main">
      <div className="panel map-panel">
        <div className="panel-hdr">
          <span>RViz2 风格实时 SLAM 建图视图（1m 网格 · /map 生长 · 360° 激光射线 · 轨迹）</span>
          <div className="view-actions">
            <span className="mono">Pose: ({p.x.toFixed(2)}, {p.y.toFixed(2)}, {(p.yaw * 57.3).toFixed(0)}°)</span>
            <button className="btn-sm" onClick={() => onZoomView?.('rviz')}>🔍 放大</button>
            <a className="btn-sm link-btn" href="#/view/rviz" target="_blank" rel="noreferrer">↗ 新页</a>
          </div>
        </div>
        <div className="rviz-status-bar">
          <div>
            状态：<b style={{ color: '#79c0ff' }}>
              {isMapping
                ? (ms.updates > 0 ? `实时建图中（正在扫描 · 已更新 ${ms.updates} 帧）` : '启动中（等待 Gazebo + /scan 首帧...）')
                : '待机（当前预览历史地图，点启动建图开始新扫描）'}
            </b>
          </div>
          <div>已探索面积：<b>{Number(ms.explored_m2 || 0).toFixed(1)} m²</b></div>
          <div>栅格尺寸：<b>{ms.width ? `${ms.width} × ${ms.height}` : '-- × --'}</b></div>
          <div>墙体/障碍点：<b>{ms.occupied_cells || 0}</b></div>
          <div>更新帧数：<b>{ms.updates || 0} 次</b></div>
        </div>
        <div className="canvas-wrap">
          <MapCanvas
            appState={appState}
            savedMapUrl={savedMapUrl}
            savedMapMeta={savedMapMeta}
            liveMapUrl={liveMapUrl}
            liveMapMeta={liveMapMeta}
            showWaypoints={false}
          />
        </div>
        <div className="legend">
          <span><i className="dot green" /> 机器人探索轨迹</span>
          <span><i className="dot red" /> 360° 实时激光射线 (/scan)</span>
          <span><i className="dot purple" /> 机器人当前位置</span>
          <span><i className="dot orange" /> 院子动态小猫</span>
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
                fallbackText="Gazebo 3D 连续流未就绪（请先启动仿真任务）"
              />
            </div>
          )}
          <div className="feed-card">
            <div className="feed-hdr">
              <span>📷 前置 Camera 实时画面</span>
              <div className="view-actions">
                <button className="btn-sm" onClick={() => onZoomView?.('camera')}>🔍 放大</button>
                <a className="btn-sm link-btn" href="#/view/camera" target="_blank" rel="noreferrer">↗ 新页</a>
              </div>
            </div>
            <MjpegStream
              className="feed-img"
              src={apiUrl('/stream/camera')}
              alt="Robot Camera View"
              onClick={() => onZoomView?.('camera')}
              style={{ cursor: 'zoom-in' }}
              fallbackText="前置摄像头视频流未就绪（请先启动仿真或摄像头驱动）"
            />
          </div>
        </div>
      </div>

      <div className="side-col">
        <div className="panel">
          <div className="panel-hdr"><span>建图控制</span></div>
          <label className="chk">
            <input type="checkbox" checked={autoDrive} onChange={(e) => setAutoDrive(e.target.checked)} />
            仿真模式下启用自动巡航扫描建图
          </label>
          <div className="btn-row">
            <button className="btn btn-primary" onClick={startMapping}>启动建图</button>
            <button className="btn btn-danger" onClick={onStopStack}>停止任务</button>
          </div>
          <div className="form-row">
            <input type="text" value={saveName} onChange={(e) => setSaveName(e.target.value)} placeholder="保存地图名称" />
            <button className="btn btn-success" onClick={saveMap}>保存地图</button>
          </div>
        </div>

        <div className="panel">
          <div className="panel-hdr">
            <span>手动遥控建图 (/cmd_vel)</span>
            <span className="mono">{keyHint}</span>
          </div>
          <div className="teleop-pad">
            <div />
            <button className="tbtn" onMouseDown={() => sendTeleop(0.45, 0)} onMouseUp={() => sendTeleop(0, 0)}>▲ 前进</button>
            <div />
            <button className="tbtn" onMouseDown={() => sendTeleop(0, 0.9)} onMouseUp={() => sendTeleop(0, 0)}>◀ 左转</button>
            <button className="tbtn stop" onClick={() => sendTeleop(0, 0)}>■ 急停</button>
            <button className="tbtn" onMouseDown={() => sendTeleop(0, -0.9)} onMouseUp={() => sendTeleop(0, 0)}>右转 ▶</button>
            <div />
            <button className="tbtn" onMouseDown={() => sendTeleop(-0.35, 0)} onMouseUp={() => sendTeleop(0, 0)}>▼ 后退</button>
            <div />
          </div>
        </div>

        <div className="panel">
          <div className="panel-hdr">
            <span>已保存地图库</span>
            <button className="btn-sm" onClick={onRefreshMaps}>刷新</button>
          </div>
          <div className="maps-list">
            {maps.length > 0 ? maps.map((m) => (
              <div className="map-item" key={m.name}>
                <span className="map-item-name">
                  <b>{m.name}</b> <span className="mono">({m.width}×{m.height})</span>
                </span>
                <div className="map-item-actions">
                  <button className="btn-sm" onClick={() => onSelectMap(m)}>预览</button>
                  <a
                    className="btn-sm link-btn"
                    href={apiUrl(`/maps/${encodeURIComponent(m.name)}/export`)}
                    download
                  >
                    下载 ZIP
                  </a>
                  <button
                    className="btn-sm btn-sm-danger"
                    disabled={deletingMap === m.name}
                    onClick={() => deleteMap(m.name)}
                  >
                    {deletingMap === m.name ? '删除中...' : '删除'}
                  </button>
                </div>
              </div>
            )) : (
              <div className="mono">暂无已保存地图</div>
            )}
          </div>
        </div>

        <div className="panel">
          <div className="panel-hdr"><span>建图与系统事件日志</span></div>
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
