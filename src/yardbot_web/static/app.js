let appState = null;
let mapsCatalog = [];
let mapImg = new Image();
let mapMeta = { width: 239, height: 199, resolution: 0.05, origin: [-5.97, -4.97, 0] };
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
    mapMeta = { width: found.width, height: found.height, resolution: found.resolution, origin: found.origin };
    mapImg.src = `/api/maps/${encodeURIComponent(name)}.png?t=${Date.now()}`;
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

// Coordinate conversion between world (x,y) and canvas (cx,cy)
function getTransform(canvas) {
  const pad = 24;
  const mw = Math.max(1, mapMeta.width);
  const mh = Math.max(1, mapMeta.height);
  const scale = Math.min((canvas.width - pad * 2) / mw, (canvas.height - pad * 2) / mh);
  const ox = (canvas.width - mw * scale) / 2;
  const oy = (canvas.height - mh * scale) / 2;
  return { scale, ox, oy, mw, mh };
}

function worldToCanvas(wx, wy, canvas) {
  const { scale, ox, oy, mh } = getTransform(canvas);
  const px = (wx - mapMeta.origin[0]) / mapMeta.resolution;
  const py = mh - (wy - mapMeta.origin[1]) / mapMeta.resolution;
  return [ox + px * scale, oy + py * scale];
}

function canvasToWorld(cx, cy, canvas) {
  const { scale, ox, oy, mh } = getTransform(canvas);
  const px = (cx - ox) / scale;
  const py = (cy - oy) / scale;
  const wx = mapMeta.origin[0] + px * mapMeta.resolution;
  const wy = mapMeta.origin[1] + (mh - py) * mapMeta.resolution;
  return [Number(wx.toFixed(2)), Number(wy.toFixed(2))];
}

function drawCanvas(canvas, showWaypoints) {
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#0b1019';
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  const { scale, ox, oy, mw, mh } = getTransform(canvas);
  if (mapImg.complete && mapImg.naturalWidth > 0) {
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImg, ox, oy, mw * scale, mh * scale);
  }
  ctx.strokeStyle = '#2d4668';
  ctx.lineWidth = 2;
  ctx.strokeRect(ox, oy, mw * scale, mh * scale);

  if (appState) {
    // Trail
    if (appState.trail && appState.trail.length > 1) {
      ctx.strokeStyle = '#3fb950';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      appState.trail.forEach((pt, i) => {
        const [x, y] = worldToCanvas(pt[0], pt[1], canvas);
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
        const [x, y] = worldToCanvas(pt[0], pt[1], canvas);
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    // Wandering cats
    if (appState.cats && appState.cats.length) {
      const catColors = { cat_orange: '#f59e0b', cat_calico: '#f8fafc', cat_black: '#64748b' };
      for (const cat of appState.cats) {
        const [cx, cy] = worldToCanvas(cat.x, cat.y, canvas);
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

    // LaserScan points
    if (appState.scan_points && appState.scan_points.length) {
      ctx.fillStyle = '#f85149';
      for (const pt of appState.scan_points) {
        const [x, y] = worldToCanvas(pt[0], pt[1], canvas);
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
      const [x, y] = worldToCanvas(wp.x, wp.y, canvas);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.setLineDash([]);

    waypoints.forEach((wp, i) => {
      const [x, y] = worldToCanvas(wp.x, wp.y, canvas);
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
    const [rx, ry] = worldToCanvas(p.x, p.y, canvas);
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
  const [wx, wy] = canvasToWorld(cx, cy, canvas);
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

    // Refresh live map image during mapping every 2s
    if (s.active_stack === 'mapping' && s.live_map_meta && Date.now() - lastMapRefresh > 2000) {
      mapMeta = s.live_map_meta;
      mapImg.src = `/api/map/live.png?t=${Date.now()}`;
      lastMapRefresh = Date.now();
    }

    // Events
    const evEl = document.getElementById('event-log');
    evEl.innerHTML = (s.events || []).map(ev => `
      <div class="evt-item ${ev.level || 'info'}"><b>[${ev.time || ''}]</b> ${ev.message}</div>
    `).join('');

    drawAllCanvases();
  } catch (err) {
    // ignore transient poll errors
  }
}

mapImg.onload = drawAllCanvases;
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
  }, 400);
}
