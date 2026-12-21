let appState = null;
let mapsCatalog = [];
let savedMapImg = new Image();
let liveMapImg = new Image();
let liveMapLoaded = false;
let savedMapMeta = { width: 239, height: 199, resolution: 0.05, origin: [-5.97, -4.97, 0] };
let liveMapMeta = null;
let waypoints = [];
let uploadBase64 = '';
let lastMapRefresh = 0;

function showToast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.classList.remove('hidden');
  clearTimeout(window._toastTimer);
  window._toastTimer = setTimeout(() => el.classList.add('hidden'), 3200);
}

async function api(url, method = 'GET', body = null) {
  const opts = { method, headers: {} };
  if (body !== null) {
    opts.headers['Content-Type'] = 'application/json';
    opts.body = JSON.stringify(body);
  }
  const r = await fetch(url, opts);
  return await r.json();
}

function switchTab(name) {
  document.querySelectorAll('.tab-btn').forEach(b => b.classList.toggle('active', b.dataset.tab === name));
  document.querySelectorAll('.tab-panel').forEach(p => p.classList.toggle('active', p.id === 'tab-' + name));
  if (name === 'faces') {
    refreshFaces();
    refreshEnrollSnap();
  }
  if (name === 'hardware') {
    sniffHardware();
  }
  drawAllCanvases();
}

async function setMode(mode) {
  const res = await api('/api/mode', 'POST', { mode });
  if (res.ok) {
    showToast(mode === 'sim' ? '已切换为【仿真模式 (Gazebo)】' : '已切换为【物理世界 (真机传感器)】');
    renderSensors(res.sensors || []);
    pollState();
  }
}

async function probeSensorsNow() {
  const res = await api('/api/sensors');
  renderSensors(res.sensors || []);
  showToast('传感器实时探测已刷新');
}

function renderSensors(sensors) {
  const bar = document.getElementById('sensor-bar');
  bar.innerHTML = sensors.map(s => `
    <div class="sensor-card ${s.ok ? 'ok' : 'err'}">
      <span class="dot"></span>
      <div>
        <div class="s-name">${s.name}</div>
        <div class="s-detail">${s.detail}</div>
      </div>
    </div>
  `).join('');
}

async function stopAllStacks() {
  const res = await api('/api/stack/stop', 'POST', {});
  showToast(res.message || '已停止');
  pollState();
}

async function startMapping() {
  const autoDrive = document.getElementById('chk-auto-map').checked;
  liveMapLoaded = false;
  liveMapMeta = null;
  liveMapImg = new Image();
  liveMapImg.onload = () => { liveMapLoaded = true; drawAllCanvases(); };
  document.getElementById('slam-phase').textContent = '启动中（加载 Gazebo + slam_toolbox，约 20s）...';
  document.getElementById('slam-area').textContent = '0.0 m²';
  document.getElementById('slam-dim').textContent = '-- × --';
  document.getElementById('slam-occ').textContent = '0';
  document.getElementById('slam-upd').textContent = '0 次';
  drawAllCanvases();
  const res = await api('/api/mapping/start', 'POST', { auto_drive: autoDrive });
  showToast(res.message || '建图已启动');
  pollState();
}

async function saveMap() {
  const name = document.getElementById('input-map-name').value.trim() || 'courtyard_map';
  showToast('正在保存当前 SLAM 地图...');
  const res = await api('/api/mapping/save', 'POST', { name });
  showToast(res.message || (res.ok ? '保存成功' : '保存失败'));
  refreshMaps();
}

function teleop(vx, wz) {
  api('/api/teleop', 'POST', { vx, wz });
}
function teleopPulse(vx, wz) {
  teleop(vx, wz);
  setTimeout(() => teleop(0, 0), 450);
}

async function refreshMaps() {
  const res = await api('/api/maps');
  mapsCatalog = res.maps || [];
  const listEl = document.getElementById('saved-maps-list');
  const selEl = document.getElementById('select-nav-map');
  if (!mapsCatalog.length) {
    listEl.innerHTML = '<div class="mono">暂无已保存地图</div>';
    selEl.innerHTML = '<option value="courtyard_map">courtyard_map</option>';
    return;
  }
  listEl.innerHTML = mapsCatalog.map(m => `
    <div class="map-item">
      <span><b>${m.name}</b> <span class="mono">${m.width}×${m.height} @ ${m.resolution}m</span></span>
      <button class="btn-sm" onclick="selectMapForPreview('${m.name}')">预览</button>
    </div>
  `).join('');
  const prev = selEl.value || res.active_map;
  selEl.innerHTML = mapsCatalog.map(m => `<option value="${m.name}" ${m.name === prev ? 'selected' : ''}>${m.name} (${m.width}×${m.height})</option>`).join('');
  selectMapForPreview(selEl.value || mapsCatalog[0].name);
}

function selectMapForPreview(name) {
  const found = mapsCatalog.find(m => m.name === name);
  if (found) {
    savedMapMeta = { width: found.width, height: found.height, resolution: found.resolution, origin: found.origin };
    savedMapImg.src = `/api/maps/${encodeURIComponent(name)}.png?t=${Date.now()}`;
  }
}

async function startNavigation() {
  const m = document.getElementById('select-nav-map').value || 'courtyard_map';
  selectMapForPreview(m);
  const res = await api('/api/nav/start', 'POST', { map: m });
  showToast(res.message || '导航系统启动中');
  pollState();
}

function loadPresetRoute() {
  waypoints = [
    { x: 2.4, y: -3.0, yaw: 1.57, name: '东南角(绕快递箱前)', pause: 0.5 },
    { x: 2.4, y: 0.7, yaw: 1.57, name: '东侧花径(已绕障)', pause: 0.5 },
    { x: 1.7, y: 1.7, yaw: 0.785, name: '东北区(老王打招呼点)', pause: 3.5 },
    { x: 0.0, y: 2.8, yaw: 3.14, name: '北侧门廊', pause: 0.5 },
    { x: -2.4, y: 2.6, yaw: -1.57, name: '西北角(绕花盆箱前)', pause: 0.5 },
    { x: -1.8, y: -0.4, yaw: -2.356, name: '西南区(访客核验点)', pause: 3.0 },
    { x: 0.0, y: -3.4, yaw: 0.0, name: '返回南门闭环', pause: 0.5 },
  ];
  updateWpCount();
  drawAllCanvases();
  showToast('已载入 7 点院子避障与打招呼推荐路线');
}

function undoWaypoint() { waypoints.pop(); updateWpCount(); drawAllCanvases(); }
function clearWaypoints() { waypoints = []; updateWpCount(); drawAllCanvases(); }
function updateWpCount() { document.getElementById('wp-count').textContent = `${waypoints.length} 航点`; }

async function updateFaceConfig() {
  const greet_enabled = document.getElementById('chk-greet').checked;
  const match_threshold = parseFloat(document.getElementById('range-thresh').value);
  await api('/api/faces/config', 'POST', { greet_enabled, match_threshold });
}

async function startPatrol() {
  if (!waypoints.length) {
    showToast('请先在地图上点击划定路线，或点击【载入推荐院子路线】');
    return;
  }
  const greet_enabled = document.getElementById('chk-greet').checked;
  const match_threshold = parseFloat(document.getElementById('range-thresh').value);
  const loop = document.getElementById('chk-loop').checked;
  const res = await api('/api/nav/patrol', 'POST', { waypoints, greet_enabled, match_threshold, loop });
  showToast(res.message || (res.ok ? '巡逻已启动' : '启动失败'));
}

async function stopPatrol() {
  const res = await api('/api/nav/stop', 'POST', {});
  showToast(res.message || '已急停');
}

// Face Enrollment
function previewUploadFace(input) {
  const file = input.files && input.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = e => {
    uploadBase64 = e.target.result;
    document.getElementById('upload-preview').src = uploadBase64;
    document.getElementById('upload-preview-wrap').classList.remove('hidden');
  };
  reader.readAsDataURL(file);
}

async function enrollUploadedFace() {
  const name = document.getElementById('face-name').value.trim();
  const greeting = document.getElementById('face-greeting').value.trim();
  if (!name) return showToast('请先输入熟人姓名');
  if (!uploadBase64) return showToast('请先选择一张人像照片');
  const res = await api('/api/faces/enroll', 'POST', { source: 'upload', name, greeting, image_base64: uploadBase64 });
  if (res.ok) {
    showToast(`录入成功：【${name}】已热更新至巡逻比对库`);
    document.getElementById('face-name').value = '';
    document.getElementById('face-greeting').value = '';
    refreshFaces();
  } else {
    showToast(res.error || '录入失败');
  }
}

function refreshEnrollSnap() {
  document.getElementById('enroll-cam-stream').src = `/api/camera/snapshot.jpg?t=${Date.now()}`;
}

async function enrollFromCamera() {
  const name = document.getElementById('face-name').value.trim();
  const greeting = document.getElementById('face-greeting').value.trim();
  if (!name) return showToast('请先输入熟人姓名');
  const res = await api('/api/faces/enroll', 'POST', { source: 'camera', name, greeting });
  if (res.ok) {
    showToast(`抓拍录入成功：【${name}】已加入熟人库`);
    refreshFaces();
  } else {
    showToast(res.error || '抓拍失败');
  }
}

async function refreshFaces() {
  const res = await api('/api/faces');
  const el = document.getElementById('faces-gallery');
  const faces = res.faces || [];
  if (!faces.length) {
    el.innerHTML = '<div class="mono">暂无已录入熟人</div>';
    return;
  }
  el.innerHTML = faces.map(f => `
    <div class="face-card">
      <img src="${f.image_url}?t=${Date.now()}" alt="${f.name}" />
      <div class="face-info">
        <h4>${f.name}</h4>
        <p>“${f.greeting}”</p>
        <div class="face-meta">
          <span>${f.created_at || ''}</span>
          <button class="btn-sm" onclick="deleteFace('${encodeURIComponent(f.key)}')">删除</button>
        </div>
      </div>
    </div>
  `).join('');
}

async function deleteFace(key) {
  await api(`/api/faces/${key}`, 'DELETE');
  showToast('已从熟人库移除');
  refreshFaces();
}

// Hardware Sniffing & Real Driver Controls
async function sniffHardware() {
  const d = await api('/api/hardware/sniff');
  const cams = d.cameras || [];
  const lidars = d.lidars || [];
  const chassis = d.chassis || [];
  const run = d.running || {};

  // Update running pills
  for (const k of ['camera', 'lidar', 'chassis']) {
    const el = document.getElementById('hw-st-' + k);
    if (el) {
      el.textContent = run[k] ? '运行中' : '未启动';
      el.classList.toggle('on', !!run[k]);
    }
  }

  // Render sniffed lists
  document.getElementById('hw-list-cameras').innerHTML = cams.length
    ? cams.map(c => `<div class="hw-item ${c.readable ? '' : 'warn'}"><b>${c.device}</b> — ${c.name}<br/><span class="mono">${c.status}</span></div>`).join('')
    : '<div class="mono">未嗅探到 /dev/video* 物理摄像头（插入 USB 摄像头后重新嗅探）</div>';

  document.getElementById('hw-list-lidars').innerHTML = lidars.length
    ? lidars.map(l => `<div class="hw-item ${l.readable ? '' : 'warn'}"><b>${l.device}</b> — ${l.info}<br/><span class="mono">${l.status}</span></div>`).join('')
    : '<div class="mono">未嗅探到 /dev/ttyUSB* 或 /dev/rplidar* 雷达串口</div>';

  document.getElementById('hw-list-chassis').innerHTML = chassis.length
    ? chassis.map(c => `<div class="hw-item ${c.readable ? '' : 'warn'}"><b>${c.device}</b> [${c.type}] — ${c.info}<br/><span class="mono">${c.status}</span></div>`).join('')
    : '<div class="mono">未嗅探到 CAN / UART 底盘接口</div>';

  // Populate selects
  if (cams.length) {
    document.getElementById('hw-cam-dev').innerHTML = cams.map(c => `<option value="${c.device}">${c.device} (${c.name})</option>`).join('');
  }
  if (lidars.length) {
    document.getElementById('hw-lidar-port').innerHTML = lidars.map(l => `<option value="${l.device}">${l.device}</option>`).join('');
  }
  if (chassis.length) {
    document.getElementById('hw-chassis-port').innerHTML = chassis.map(c => `<option value="${c.device}">${c.device} [${c.type}]</option>`).join('');
  }
  showToast(`硬件嗅探完成：摄像头 ${cams.length} · 雷达串口 ${lidars.length} · 底盘接口 ${chassis.length}`);
}

async function startHw(target) {
  let payload = { target };
  if (target === 'camera') {
    const [w, h] = document.getElementById('hw-cam-res').value.split('x').map(Number);
    payload.device = document.getElementById('hw-cam-dev').value;
    payload.width = w; payload.height = h; payload.fps = 15;
  } else if (target === 'lidar') {
    payload.port = document.getElementById('hw-lidar-port').value;
    payload.brand = document.getElementById('hw-lidar-brand').value;
    payload.baudrate = Number(document.getElementById('hw-lidar-baud').value);
  } else if (target === 'chassis') {
    payload.port = document.getElementById('hw-chassis-port').value;
    payload.protocol = document.getElementById('hw-chassis-proto').value;
  }
  const res = await api('/api/hardware/start', 'POST', payload);
  showToast(res.message || '操作已发送');
  sniffHardware();
}

async function stopHw(target) {
  const res = await api('/api/hardware/stop', 'POST', { target });
  showToast(res.message || '已停止');
  sniffHardware();
}

// Coordinate conversion between world (x,y) and canvas (cx,cy)
function getTransform(canvas, meta) {
  const pad = 28;
  const mw = Math.max(1, meta.width);
  const mh = Math.max(1, meta.height);
  const scale = Math.min((canvas.width - pad * 2) / mw, (canvas.height - pad * 2) / mh);
  const ox = (canvas.width - mw * scale) / 2;
  const oy = (canvas.height - mh * scale) / 2;
  return { scale, ox, oy, mw, mh };
}

function worldToCanvas(wx, wy, canvas, meta) {
  const { scale, ox, oy, mh } = getTransform(canvas, meta);
  const px = (wx - meta.origin[0]) / meta.resolution;
  const py = mh - (wy - meta.origin[1]) / meta.resolution;
  return [ox + px * scale, oy + py * scale];
}

function canvasToWorld(cx, cy, canvas, meta) {
  const { scale, ox, oy, mh } = getTransform(canvas, meta);
  const px = (cx - ox) / scale;
  const py = (cy - oy) / scale;
  const wx = meta.origin[0] + px * meta.resolution;
  const wy = meta.origin[1] + (mh - py) * meta.resolution;
  return [Number(wx.toFixed(2)), Number(wy.toFixed(2))];
}

function drawRvizGrid(ctx, canvas, meta) {
  // Draw RViz2-style 1m metric grid and Origin (0,0) X/Y axes
  const stepPx = (1.0 / meta.resolution) * getTransform(canvas, meta).scale;
  if (stepPx >= 12) {
    ctx.strokeStyle = 'rgba(95, 118, 150, 0.22)';
    ctx.lineWidth = 1;
    const [gx0, gy0] = worldToCanvas(0, 0, canvas, meta);
    for (let x = gx0 % stepPx; x < canvas.width; x += stepPx) {
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); ctx.stroke();
    }
    for (let y = gy0 % stepPx; y < canvas.height; y += stepPx) {
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); ctx.stroke();
    }
    // Origin axes (Red +X, Green +Y)
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#f85149';
    ctx.beginPath(); ctx.moveTo(gx0, gy0); ctx.lineTo(gx0 + 26, gy0); ctx.stroke();
    ctx.strokeStyle = '#3fb950';
    ctx.beginPath(); ctx.moveTo(gx0, gy0); ctx.lineTo(gx0, gy0 - 26); ctx.stroke();
  }
}

function drawCanvas(canvas, showWaypoints) {
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#151b26';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  const isMappingMode = !showWaypoints && appState && appState.active_stack === 'mapping';
  const useLive = isMappingMode && liveMapMeta && liveMapLoaded;
  const meta = isMappingMode ? (liveMapMeta || { width: 240, height: 200, resolution: 0.05, origin: [-6.0, -5.0, 0] }) : savedMapMeta;
  const imgObj = isMappingMode ? (useLive ? liveMapImg : null) : savedMapImg;

  const { scale, ox, oy, mw, mh } = getTransform(canvas, meta);
  if (imgObj && imgObj.complete && imgObj.naturalWidth > 0) {
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(imgObj, ox, oy, mw * scale, mh * scale);
  }

  drawRvizGrid(ctx, canvas, meta);

  if (imgObj && imgObj.complete && imgObj.naturalWidth > 0) {
    ctx.strokeStyle = isMappingMode ? '#3fb950' : '#2d4668';
    ctx.lineWidth = 2;
    ctx.strokeRect(ox, oy, mw * scale, mh * scale);
  }

  if (isMappingMode && !useLive) {
    ctx.fillStyle = 'rgba(13, 19, 32, 0.78)';
    ctx.fillRect(canvas.width / 2 - 220, canvas.height / 2 - 36, 440, 72);
    ctx.strokeStyle = '#58a6ff';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(canvas.width / 2 - 220, canvas.height / 2 - 36, 440, 72);
    ctx.fillStyle = '#79c0ff';
    ctx.font = 'bold 15px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('正在初始化 Gazebo + slam_toolbox 实时建图...', canvas.width / 2, canvas.height / 2 - 6);
    ctx.fillStyle = '#9eb0c7';
    ctx.font = '12px sans-serif';
    ctx.fillText('等待激光雷达 /scan 首帧数据到达后自动实时绘制地图', canvas.width / 2, canvas.height / 2 + 18);
  }

  if (appState) {
    // Trail
    if (appState.trail && appState.trail.length > 1) {
      ctx.strokeStyle = '#3fb950';
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      appState.trail.forEach((pt, i) => {
        const [x, y] = worldToCanvas(pt[0], pt[1], canvas, meta);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    // Nav2 Global Plan
    if (showWaypoints && appState.global_plan && appState.global_plan.length > 1) {
      ctx.strokeStyle = '#f2cc60';
      ctx.lineWidth = 3;
      ctx.beginPath();
      appState.global_plan.forEach((pt, i) => {
        const [x, y] = worldToCanvas(pt[0], pt[1], canvas, meta);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    // Wandering cats (only in navigation mode)
    if (showWaypoints && appState.cats && appState.cats.length) {
      const catColors = { cat_orange: '#f59e0b', cat_calico: '#f8fafc', cat_black: '#64748b' };
      for (const cat of appState.cats) {
        const [cx, cy] = worldToCanvas(cat.x, cat.y, canvas, meta);
        ctx.fillStyle = catColors[cat.name] || '#f59e0b';
        ctx.beginPath();
        ctx.arc(cx, cy, 8, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = '#111827';
        ctx.lineWidth = 2;
        ctx.stroke();
        ctx.fillStyle = '#fef3c7';
        ctx.font = 'bold 10px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(cat.label, cx, cy - 12);
      }
    }

    // RViz2-style 360-degree LaserScan rays + hit dots
    if (appState.scan_points && appState.scan_points.length) {
      const p = appState.robot_pose || { x: 0, y: 0 };
      const [rx, ry] = worldToCanvas(p.x, p.y, canvas, meta);
      if (isMappingMode) {
        ctx.strokeStyle = 'rgba(248, 81, 73, 0.22)';
        ctx.lineWidth = 1;
        for (const pt of appState.scan_points) {
          const [x, y] = worldToCanvas(pt[0], pt[1], canvas, meta);
          ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(x, y); ctx.stroke();
        }
      }
      ctx.fillStyle = '#ff4545';
      for (const pt of appState.scan_points) {
        const [x, y] = worldToCanvas(pt[0], pt[1], canvas, meta);
        ctx.fillRect(x - 2, y - 2, 4, 4);
      }
    }
  }

  // User-drawn waypoints
  if (showWaypoints && waypoints.length) {
    ctx.strokeStyle = '#58a6ff';
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    waypoints.forEach((wp, i) => {
      const [x, y] = worldToCanvas(wp.x, wp.y, canvas, meta);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.setLineDash([]);

    waypoints.forEach((wp, i) => {
      const [x, y] = worldToCanvas(wp.x, wp.y, canvas, meta);
      const isCur = appState && appState.current_wp_idx === i;
      ctx.fillStyle = isCur ? '#f2cc60' : '#2f81f7';
      ctx.beginPath();
      ctx.arc(x, y, 11, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.fillStyle = '#fff';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(i + 1), x, y);
    });
  }

  // Robot pose arrow
  if (appState && appState.robot_pose) {
    const p = appState.robot_pose;
    const [rx, ry] = worldToCanvas(p.x, p.y, canvas, meta);
    ctx.save();
    ctx.translate(rx, ry);
    ctx.rotate(-p.yaw);
    ctx.fillStyle = '#d2a8ff';
    ctx.beginPath();
    ctx.moveTo(13, 0);
    ctx.lineTo(-9, -8);
    ctx.lineTo(-5, 0);
    ctx.lineTo(-9, 8);
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.restore();
  }
}

function drawAllCanvases() {
  drawCanvas(document.getElementById('mapping-canvas'), false);
  drawCanvas(document.getElementById('nav-canvas'), true);
}

// Click to add waypoint on nav-canvas
document.getElementById('nav-canvas').addEventListener('click', (e) => {
  const canvas = e.currentTarget;
  const rect = canvas.getBoundingClientRect();
  const cx = (e.clientX - rect.left) * (canvas.width / rect.width);
  const cy = (e.clientY - rect.top) * (canvas.height / rect.height);
  const [wx, wy] = canvasToWorld(cx, cy, canvas, savedMapMeta);
  let yaw = 0.0;
  if (waypoints.length > 0) {
    const prev = waypoints[waypoints.length - 1];
    yaw = Number(Math.atan2(wy - prev.y, wx - prev.x).toFixed(2));
  }
  waypoints.push({ x: wx, y: wy, yaw, name: `自定义航点 ${waypoints.length + 1}`, pause: 1.5 });
  updateWpCount();
  drawAllCanvases();
});

async function pollState() {
  try {
    const s = await api('/api/state');
    appState = s;

    // Mode buttons
    document.getElementById('btn-mode-sim').classList.toggle('active', s.mode === 'sim');
    document.getElementById('btn-mode-real').classList.toggle('active', s.mode === 'real');

    // Sys pill
    const sys = s.sys || {};
    document.getElementById('sys-pill').textContent = `RAM ${sys.ram_used_mb || 0}/${sys.ram_total_mb || 6833}MB | CPU ${sys.cpu_temp_c || 0}°C | Load ${sys.load1 || 0}`;

    // Stack badge
    const mapNames = { idle: '待机', mapping: '建图中 (SLAM)', navigation: '导航巡逻中 (Nav2)' };
    document.getElementById('stack-badge').textContent = `当前状态：${mapNames[s.active_stack] || s.active_stack} · ${s.mode === 'sim' ? '仿真' : '真机'}`;

    // Sensors
    renderSensors(s.sensors || []);

    // Pose & status text
    const p = s.robot_pose || { x: 0, y: 0, yaw: 0 };
    document.getElementById('map-pose-txt').textContent = `Pose: (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${(p.yaw * 57.3).toFixed(0)}°)`;
    document.getElementById('nav-status-txt').textContent = `状态：${s.patrol_status}`;

    // Update RViz2-style SLAM status bar
    const ms = s.map_stats || { updates: 0, width: 0, height: 0, explored_m2: 0, occupied_cells: 0 };
    if (s.active_stack === 'mapping') {
      document.getElementById('slam-phase').textContent = ms.updates > 0
        ? `实时建图中（正在扫描 · 已更新 ${ms.updates} 帧）`
        : '启动中（等待 Gazebo + /scan 首帧...）';
      document.getElementById('slam-area').textContent = `${Number(ms.explored_m2 || 0).toFixed(1)} m²`;
      document.getElementById('slam-dim').textContent = ms.width ? `${ms.width} × ${ms.height}` : '-- × --';
      document.getElementById('slam-occ').textContent = `${ms.occupied_cells || 0}`;
      document.getElementById('slam-upd').textContent = `${ms.updates || 0} 次`;
      if (s.live_map_meta && Date.now() - lastMapRefresh > 800) {
        liveMapMeta = s.live_map_meta;
        liveMapImg.src = `/api/map/live.png?t=${Date.now()}`;
        lastMapRefresh = Date.now();
      }
    } else {
      document.getElementById('slam-phase').textContent = '待机（当前预览历史地图，点启动建图开始新扫描）';
    }

    // Events (populate both Navigation and Mapping event logs)
    const evHtml = (s.events || []).map(ev => `
      <div class="evt-item ${ev.level || 'info'}"><b>[${ev.time || ''}]</b> ${ev.message}</div>
    `).join('');
    document.getElementById('event-log').innerHTML = evHtml;
    const mapEvEl = document.getElementById('map-event-log');
    if (mapEvEl) mapEvEl.innerHTML = evHtml;

    drawAllCanvases();
  } catch (err) {
    // ignore transient poll errors
  }
}

savedMapImg.onload = drawAllCanvases;
liveMapImg.onload = () => { liveMapLoaded = true; drawAllCanvases(); };
if (location.hash === '#navigation') switchTab('navigation');
else if (location.hash === '#faces') switchTab('faces');
refreshMaps();
refreshFaces();
loadPresetRoute();
pollState();
if (!location.search.includes('once=1')) {
  setInterval(pollState, 1000);
  setInterval(() => {
    const navTab = document.getElementById('tab-navigation');
    if (navTab && navTab.classList.contains('active')) {
      document.getElementById('nav-cam-stream').src = `/api/camera/snapshot.jpg?t=${Date.now()}`;
    }
    const hwTab = document.getElementById('tab-hardware');
    if (hwTab && hwTab.classList.contains('active')) {
      document.getElementById('hw-cam-view').src = `/api/camera/snapshot.jpg?t=${Date.now()}`;
    }
  }, 400);
}
