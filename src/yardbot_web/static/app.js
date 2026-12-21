let appState = null;
let mapsCatalog = [];
let savedMapImg = new Image();
let liveMapImg = new Image();
let liveMapLoaded = false;
let savedMapMeta = { width: 239, height: 199, resolution: 0.05, origin: [-5.97, -4.97, 0] };
let liveMapMeta = null;
let waypoints = [];
let savedRoutes = [];
let uploadBase64 = '';
let lastMapRefresh = 0;

// Robustness & UX state
let pollFailCount = 0;
let isDisconnected = false;
const SIM_BOOT_ESTIMATE_SEC = 25;
let simBootActive = false;
let simBootStartTs = 0;
let simBootTimer = null;
let savedHwConfig = null;
let currentLogTarget = '';
const activeTeleopKeys = new Set();
let lastTeleopSentTs = 0;
let lastTeleopCmd = '';
let keyupStopTimer = null;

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
  if (name !== 'mapping' && activeTeleopKeys.size > 0) {
    activeTeleopKeys.clear();
    teleop(0, 0);
    resetTeleopHint();
  }
  if (name === 'navigation') {
    refreshSavedRoutes();
  }
  if (name === 'faces') {
    refreshFaces();
    refreshEnrollSnap();
  }
  if (name === 'hardware') {
    loadHwConfig().then(() => sniffHardware());
  }
  drawAllCanvases();
}

async function setMode(mode) {
  const res = await api('/api/mode', 'POST', { mode });
  if (res.ok) {
    if (mode === 'real') stopSimBootProgress(false);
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

function isScanOnline(state) {
  if (!state || !Array.isArray(state.sensors)) return false;
  const lidar = state.sensors.find(s => s.id === 'lidar');
  return !!(lidar && lidar.ok);
}

function updateSimBootUI() {
  if (!simBootActive) return;
  const elapsed = (Date.now() - simBootStartTs) / 1000;
  const remaining = Math.max(0, Math.ceil(SIM_BOOT_ESTIMATE_SEC - elapsed));
  const pct = elapsed < SIM_BOOT_ESTIMATE_SEC
    ? Math.min(95, Math.round((elapsed / SIM_BOOT_ESTIMATE_SEC) * 95))
    : 95;
  const bar = document.getElementById('sim-boot-bar-fill');
  const cd = document.getElementById('sim-boot-countdown');
  if (bar) bar.style.width = `${pct}%`;
  if (cd) {
    cd.textContent = remaining > 0
      ? `预计剩余 ${remaining}s（Gazebo 初始化）`
      : 'Gazebo 加载中，等待 /scan 首帧上线...';
  }
}

function startSimBootProgress(stackName) {
  const mode = appState ? appState.mode : 'sim';
  if (mode !== 'sim' || isScanOnline(appState)) return;
  simBootActive = true;
  simBootStartTs = Date.now();
  const banner = document.getElementById('sim-boot-banner');
  const title = document.getElementById('sim-boot-title');
  if (title) {
    title.textContent = stackName === 'mapping'
      ? '仿真建图启动中（正在初始化 Gazebo + slam_toolbox，等待 /scan 上线）...'
      : '仿真导航启动中（正在初始化 Gazebo + Nav2，等待 /scan 上线）...';
  }
  if (banner) banner.classList.remove('hidden');
  clearInterval(simBootTimer);
  updateSimBootUI();
  simBootTimer = setInterval(updateSimBootUI, 250);
}

function stopSimBootProgress(ready = false) {
  if (!simBootActive && !simBootTimer) return;
  clearInterval(simBootTimer);
  simBootTimer = null;
  simBootActive = false;
  const banner = document.getElementById('sim-boot-banner');
  const bar = document.getElementById('sim-boot-bar-fill');
  const cd = document.getElementById('sim-boot-countdown');
  if (ready) {
    if (bar) bar.style.width = '100%';
    if (cd) cd.textContent = '/scan 已在线，仿真启动完成';
    setTimeout(() => {
      if (!simBootActive && banner) banner.classList.add('hidden');
    }, 650);
  } else if (banner) {
    banner.classList.add('hidden');
  }
}

async function stopAllStacks() {
  stopSimBootProgress(false);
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
  document.getElementById('slam-phase').textContent = '启动中（加载 Gazebo + slam_toolbox，约 25s）...';
  document.getElementById('slam-area').textContent = '0.0 m²';
  document.getElementById('slam-dim').textContent = '-- × --';
  document.getElementById('slam-occ').textContent = '0';
  document.getElementById('slam-upd').textContent = '0 次';
  drawAllCanvases();
  startSimBootProgress('mapping');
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
  startSimBootProgress('navigation');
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

async function refreshSavedRoutes() {
  try {
    const res = await api('/api/routes');
    savedRoutes = Array.isArray(res.routes) ? res.routes : [];
    const sel = document.getElementById('select-saved-route');
    if (!sel) return;
    const prev = sel.value;
    if (!savedRoutes.length) {
      sel.innerHTML = '<option value="">暂无已存路线</option>';
      return;
    }
    sel.innerHTML = savedRoutes.map((r, i) => {
      const cnt = Array.isArray(r.waypoints) ? r.waypoints.length : 0;
      const label = `${r.name || ('路线 ' + (i + 1))} (${cnt} 点)`;
      return `<option value="${i}">${label}</option>`;
    }).join('');
    if (prev !== '' && Number(prev) < savedRoutes.length) {
      sel.value = prev;
    }
  } catch (err) {
    // ignore transient error
  }
}

async function saveCurrentRoute() {
  if (!waypoints.length) {
    showToast('请先在地图上划定航点后再保存路线');
    return;
  }
  await refreshSavedRoutes();
  const input = document.getElementById('input-route-name');
  const rawName = input ? input.value.trim() : '';
  const name = rawName || `巡逻路线_${new Date().toLocaleTimeString('zh-CN', { hour12: false })}`;
  const entry = {
    name,
    saved_at: new Date().toLocaleString('zh-CN', { hour12: false }),
    waypoints: waypoints.map(w => ({ ...w })),
  };
  const existIdx = savedRoutes.findIndex(r => r && r.name === name);
  if (existIdx >= 0) {
    savedRoutes[existIdx] = entry;
  } else {
    savedRoutes.unshift(entry);
  }
  const res = await api('/api/routes/save', 'POST', { routes: savedRoutes });
  if (res.ok) {
    if (input) input.value = '';
    await refreshSavedRoutes();
    const sel = document.getElementById('select-saved-route');
    const newIdx = savedRoutes.findIndex(r => r && r.name === name);
    if (sel && newIdx >= 0) sel.value = String(newIdx);
    showToast(`路线【${name}】已保存（${waypoints.length} 个航点）`);
  } else {
    showToast(res.error || '保存路线失败');
  }
}

async function loadSavedRoute() {
  await refreshSavedRoutes();
  if (!savedRoutes.length) {
    showToast('暂无已保存路线，请先点击【保存路线】');
    return;
  }
  const sel = document.getElementById('select-saved-route');
  const idx = sel && sel.value !== '' ? Number(sel.value) : 0;
  const route = savedRoutes[idx] || savedRoutes[0];
  if (!route || !Array.isArray(route.waypoints) || !route.waypoints.length) {
    showToast('所选路线无有效航点');
    return;
  }
  waypoints = route.waypoints.map(w => ({ ...w }));
  updateWpCount();
  drawAllCanvases();
  showToast(`已加载路线【${route.name || '未命名路线'}】（${waypoints.length} 个航点）`);
}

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
function ensureSelectOption(selEl, val, label) {
  if (!selEl || val === undefined || val === null || val === '') return;
  const strVal = String(val);
  const exists = Array.from(selEl.options).some(o => o.value === strVal);
  if (!exists) {
    const opt = document.createElement('option');
    opt.value = strVal;
    opt.textContent = label || strVal;
    selEl.appendChild(opt);
  }
  selEl.value = strVal;
}

function getHwFormConfig() {
  const resParts = (document.getElementById('hw-cam-res').value || '640x480').split('x').map(Number);
  return {
    camera: {
      device: document.getElementById('hw-cam-dev').value,
      width: resParts[0] || 640,
      height: resParts[1] || 480,
      fps: 15,
    },
    lidar: {
      port: document.getElementById('hw-lidar-port').value,
      brand: document.getElementById('hw-lidar-brand').value,
      baudrate: Number(document.getElementById('hw-lidar-baud').value) || 115200,
    },
    chassis: {
      port: document.getElementById('hw-chassis-port').value,
      protocol: document.getElementById('hw-chassis-proto').value,
    },
  };
}

function applyHwConfig(raw) {
  const cfg = (raw && raw.config) ? raw.config : raw;
  if (!cfg || typeof cfg !== 'object') return;
  savedHwConfig = cfg;
  if (cfg.camera) {
    if (cfg.camera.device) ensureSelectOption(document.getElementById('hw-cam-dev'), cfg.camera.device);
    const resStr = cfg.camera.resolution || (cfg.camera.width && cfg.camera.height ? `${cfg.camera.width}x${cfg.camera.height}` : '');
    if (resStr) ensureSelectOption(document.getElementById('hw-cam-res'), resStr, resStr.replace('x', '×'));
  }
  if (cfg.lidar) {
    if (cfg.lidar.port) ensureSelectOption(document.getElementById('hw-lidar-port'), cfg.lidar.port);
    if (cfg.lidar.brand) ensureSelectOption(document.getElementById('hw-lidar-brand'), cfg.lidar.brand);
    if (cfg.lidar.baudrate) ensureSelectOption(document.getElementById('hw-lidar-baud'), String(cfg.lidar.baudrate), `波特率 ${cfg.lidar.baudrate}`);
  }
  if (cfg.chassis) {
    if (cfg.chassis.port) ensureSelectOption(document.getElementById('hw-chassis-port'), cfg.chassis.port);
    if (cfg.chassis.protocol) ensureSelectOption(document.getElementById('hw-chassis-proto'), cfg.chassis.protocol);
  }
}

async function loadHwConfig() {
  try {
    const r = await fetch('/api/hardware/config');
    if (!r.ok) return;
    const d = await r.json();
    applyHwConfig(d);
  } catch (err) {
    // backend may not have saved config yet
  }
}

function updatePermBanner(cams, lidars, chassis) {
  const unreadable = [...cams, ...lidars, ...chassis].filter(item => item && item.readable === false);
  const banner = document.getElementById('hw-perm-banner');
  const devEl = document.getElementById('hw-perm-devices');
  if (!banner) return;
  if (unreadable.length > 0) {
    if (devEl) {
      devEl.textContent = unreadable.map(u => u.device || u.name || '未知设备').join(', ');
    }
    banner.classList.remove('hidden');
  } else {
    banner.classList.add('hidden');
  }
}

function copyPermCmd() {
  const cmdEl = document.getElementById('hw-perm-cmd');
  const cmd = (cmdEl ? cmdEl.textContent : '') || 'sudo usermod -aG dialout,video $USER';
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(cmd)
      .then(() => showToast('已复制权限修复命令，执行后请重新登录生效'))
      .catch(() => fallbackCopyText(cmd));
  } else {
    fallbackCopyText(cmd);
  }
}

function fallbackCopyText(text) {
  const ta = document.createElement('textarea');
  ta.value = text;
  ta.style.position = 'fixed';
  ta.style.opacity = '0';
  document.body.appendChild(ta);
  ta.select();
  try {
    document.execCommand('copy');
    showToast('已复制权限修复命令，执行后请重新登录生效');
  } catch (err) {
    showToast('复制失败，请手动选中命令复制');
  }
  document.body.removeChild(ta);
}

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
    ? cams.map(c => `<div class="hw-item ${c.readable ? '' : 'warn'}"><b>${c.device}</b> — ${c.name}<br/><span class="mono">${c.role_guess ? c.role_guess + ' · ' : ''}${c.status}</span></div>`).join('')
    : '<div class="mono">未嗅探到 /dev/video* 物理摄像头（插入 USB 摄像头后重新嗅探）</div>';

  document.getElementById('hw-list-lidars').innerHTML = lidars.length
    ? lidars.map(l => `<div class="hw-item ${l.readable ? '' : 'warn'}"><b>${l.device}</b> — ${l.info}<br/><span class="mono">${l.role_guess ? l.role_guess + ' · ' : ''}${l.status}</span></div>`).join('')
    : '<div class="mono">未嗅探到 /dev/ttyUSB* 或 /dev/rplidar* 雷达串口</div>';

  document.getElementById('hw-list-chassis').innerHTML = chassis.length
    ? chassis.map(c => `<div class="hw-item ${c.readable ? '' : 'warn'}"><b>${c.device}</b> [${c.type}] — ${c.info}<br/><span class="mono">${c.role_guess ? c.role_guess + ' · ' : ''}${c.status}</span></div>`).join('')
    : '<div class="mono">未嗅探到 CAN / UART 底盘接口</div>';

  // Render universal bus lists (USB fingerprints, Audio/Network, I2C/GPIO)
  renderUniversalSensors(d);

  // Show/hide permission fix banner when any device has readable === false
  updatePermBanner(cams, lidars, chassis);

  // Populate selects while preserving previously selected / restored values
  const prevCam = document.getElementById('hw-cam-dev').value;
  const prevLidar = document.getElementById('hw-lidar-port').value;
  const prevChassis = document.getElementById('hw-chassis-port').value;

  if (cams.length) {
    document.getElementById('hw-cam-dev').innerHTML = cams.map(c => `<option value="${c.device}">${c.device} (${c.name})</option>`).join('');
  }
  if (lidars.length) {
    document.getElementById('hw-lidar-port').innerHTML = lidars.map(l => `<option value="${l.device}">${l.device}</option>`).join('');
  }
  if (chassis.length) {
    document.getElementById('hw-chassis-port').innerHTML = chassis.map(c => `<option value="${c.device}">${c.device} [${c.type}]</option>`).join('');
  }
  if (savedHwConfig) {
    applyHwConfig(savedHwConfig);
  } else {
    if (prevCam) ensureSelectOption(document.getElementById('hw-cam-dev'), prevCam);
    if (prevLidar) ensureSelectOption(document.getElementById('hw-lidar-port'), prevLidar);
    if (prevChassis) ensureSelectOption(document.getElementById('hw-chassis-port'), prevChassis);
  }
  showToast(`硬件嗅探完成：摄像头 ${cams.length} · 雷达串口 ${lidars.length} · 底盘接口 ${chassis.length}`);
}

async function bringupAllHw() {
  const payload = getHwFormConfig();
  const res = await api('/api/hardware/bringup_all', 'POST', payload);
  showToast(res.message || (res.ok ? '已一键启动全部真机驱动' : '一键启动真机驱动失败'));
  sniffHardware();
}

function renderUniversalSensors(d) {
  const usb = d.usb_devices || [];
  const extra = d.extra_sensors || {};
  const audio = extra.audio || [];
  const net = extra.network || [];
  const i2c = extra.i2c || [];
  const gpio = extra.gpio_spi || [];
  const sumEl = document.getElementById('hw-universal-summary');
  if (sumEl) {
    sumEl.textContent = `USB 外设 ${usb.length} · 音频 ${audio.length} · 网口 ${net.length} · I2C ${i2c.length} · GPIO/SPI ${gpio.length}`;
  }
  const usbEl = document.getElementById('hw-list-usb');
  if (usbEl) {
    usbEl.innerHTML = usb.length
      ? usb.map(u => `<div class="hw-item"><b>${u.vid_pid}</b> — ${u.product}<br/><span class="mono">${u.role_guess}</span></div>`).join('')
      : '<div class="mono">暂未检测到外部 USB 传感器</div>';
  }
  const naEl = document.getElementById('hw-list-net-audio');
  if (naEl) {
    const items = [
      ...audio.map(a => `<div class="hw-item"><b>🔊 ${a.device}</b> — ${a.info}<br/><span class="mono">${a.role_guess}</span></div>`),
      ...net.map(n => `<div class="hw-item"><b>🌐 ${n.device}</b> (${n.ip})<br/><span class="mono">${n.role_guess}</span></div>`),
    ];
    naEl.innerHTML = items.length ? items.join('') : '<div class="mono">未检测到音频或活动网口</div>';
  }
  const i2cEl = document.getElementById('hw-list-i2c');
  if (i2cEl) {
    const items = [
      ...i2c.slice(0, 8).map(i => `<div class="hw-item"><b>${i.device}</b> [${i.type}]<br/><span class="mono">${i.info}</span></div>`),
      ...gpio.slice(0, 4).map(g => `<div class="hw-item"><b>${g.device}</b> [${g.type}]<br/><span class="mono">${g.info}</span></div>`),
    ];
    i2cEl.innerHTML = items.length ? items.join('') : '<div class="mono">未检测到 I2C / GPIO 设备</div>';
  }
}

async function autoApplyHwConfig() {
  const res = await api('/api/hardware/auto_apply', 'POST', {});
  if (res.config) {
    savedHwConfig = res.config;
    applyHwConfig(res.config);
  }
  showToast(res.message || '已尝试自动填入推荐配置');
}

async function captureDiffBaseline() {
  const res = await api('/api/hardware/diff/baseline', 'POST', {});
  const st = document.getElementById('hw-diff-status');
  if (st) st.textContent = `已记录插线前快照 (${res.timestamp || '刚刚'}) — 现在请插上你的传感器，然后点「② 插线后找新设备」`;
  const box = document.getElementById('hw-diff-result');
  if (box) box.classList.add('hidden');
  showToast('已记录插线前设备快照，现在请插入传感器');
}

function bindDiscoveredDevice(role, dev) {
  if (role === 'camera') {
    ensureSelectOption(document.getElementById('hw-cam-dev'), dev);
    showToast(`已将 ${dev} 填入摄像头端口，点击「启动摄像头驱动」即可验证`);
  } else if (role === 'lidar') {
    ensureSelectOption(document.getElementById('hw-lidar-port'), dev);
    showToast(`已将 ${dev} 填入激光雷达端口，点击「启动雷达驱动」即可验证`);
  } else if (role === 'chassis') {
    ensureSelectOption(document.getElementById('hw-chassis-port'), dev);
    if (String(dev).startsWith('can')) {
      document.getElementById('hw-chassis-proto').value = 'can';
    }
    showToast(`已将 ${dev} 填入底盘控制端口，点击「启动底盘驱动」即可验证`);
  }
}

async function compareDiffSnapshot() {
  const res = await api('/api/hardware/diff/compare', 'POST', {});
  const box = document.getElementById('hw-diff-result');
  const st = document.getElementById('hw-diff-status');
  if (!res.ok) {
    showToast(res.error || '请先点击「① 插线前拍快照」');
    return;
  }
  const diff = res.diff || { added: [], removed: [], summary: '' };
  if (st) st.textContent = diff.summary || '对比完成';
  if (box) {
    if (diff.added && diff.added.length) {
      box.innerHTML = `<div><b>✅ ${diff.summary}</b></div>` + diff.added.map(item => {
        const safeDev = String(item.device || '').replace(/'/g, '');
        const bindBtns = item.kind === 'usb' ? '' : `
          <div class="btn-row" style="margin:0;">
            <button class="btn btn-outline btn-sm" onclick="bindDiscoveredDevice('camera','${safeDev}')">设为摄像头</button>
            <button class="btn btn-outline btn-sm" onclick="bindDiscoveredDevice('lidar','${safeDev}')">设为雷达</button>
            <button class="btn btn-outline btn-sm" onclick="bindDiscoveredDevice('chassis','${safeDev}')">设为底盘</button>
          </div>`;
        return `<div class="hw-diff-item"><div><b>${item.device}</b> — ${item.role_guess} <span class="mono">(${item.label})</span></div>${bindBtns}</div>`;
      }).join('');
    } else {
      box.innerHTML = `<div>${diff.summary || '未发现新插入的设备'}</div>`;
    }
    box.classList.remove('hidden');
  }
  if (res.after) renderUniversalSensors(res.after);
  showToast(diff.summary || '插拔对比完成');
}

async function copyAiHardwarePrompt() {
  const res = await api('/api/hardware/ai_prompt');
  if (!res || !res.prompt) {
    showToast('生成 AI 诊断包失败');
    return;
  }
  const text = res.prompt;
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(text)
      .then(() => showToast('已复制 AI 硬件诊断包！直接粘贴给 Cursor / ChatGPT 即可帮你对接'))
      .catch(() => fallbackCopyText(text));
  } else {
    fallbackCopyText(text);
  }
}

async function stopAllHw() {
  const res = await api('/api/hardware/stop_all', 'POST', {});
  showToast(res.message || '已停止全部真机驱动');
  sniffHardware();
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

function openHwLogs(target) {
  currentLogTarget = target;
  const labels = { camera: '摄像头', lidar: '激光雷达', chassis: '底盘' };
  document.getElementById('hw-log-title').textContent = `${labels[target] || target}驱动日志（最新 80 行）`;
  document.getElementById('hw-log-meta').textContent = '加载中...';
  document.getElementById('hw-log-content').textContent = '正在获取驱动日志...';
  document.getElementById('hw-log-modal').classList.remove('hidden');
  refreshHwLogs();
}

async function refreshHwLogs() {
  if (!currentLogTarget) return;
  const contentEl = document.getElementById('hw-log-content');
  const metaEl = document.getElementById('hw-log-meta');
  try {
    const r = await fetch(`/api/hardware/logs/${encodeURIComponent(currentLogTarget)}?lines=80`);
    let rawText = '';
    if (r.ok) {
      const ctype = r.headers.get('content-type') || '';
      if (ctype.includes('application/json')) {
        const d = await r.json();
        if (Array.isArray(d.lines)) rawText = d.lines.join('\n');
        else if (typeof d.log === 'string') rawText = d.log;
        else if (typeof d.content === 'string') rawText = d.content;
        else if (d.error) rawText = d.error;
      } else {
        rawText = await r.text();
      }
    } else {
      rawText = `获取日志失败 (HTTP ${r.status})`;
    }
    const lines = rawText ? rawText.split(/\r?\n/).slice(-80) : [];
    contentEl.textContent = lines.length ? lines.join('\n') : '暂无驱动日志输出（请先启动对应硬件驱动）';
    contentEl.scrollTop = contentEl.scrollHeight;
    metaEl.textContent = `${lines.length} 行 · 更新于 ${new Date().toLocaleTimeString('zh-CN', { hour12: false })}`;
  } catch (err) {
    contentEl.textContent = `日志请求异常：${err.message || err}`;
    metaEl.textContent = '请求失败';
  }
}

function closeHwLogs() {
  document.getElementById('hw-log-modal').classList.add('hidden');
}

function onHwLogBackdropClick(event) {
  if (event.target && event.target.id === 'hw-log-modal') {
    closeHwLogs();
  }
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
    const resp = await fetch('/api/state');
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const s = await resp.json();
    appState = s;

    // Recover from disconnect state
    if (isDisconnected) {
      isDisconnected = false;
      document.getElementById('disconnect-banner').classList.add('hidden');
      showToast('已恢复与 Jetson 控制台的连接');
    }
    pollFailCount = 0;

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

    // Simulation boot progress lifecycle
    if (simBootActive) {
      if (s.mode !== 'sim' || s.active_stack === 'idle') {
        stopSimBootProgress(false);
      } else if (isScanOnline(s)) {
        stopSimBootProgress(true);
      }
    }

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
    pollFailCount += 1;
    if (pollFailCount >= 3 && !isDisconnected) {
      isDisconnected = true;
      const banner = document.getElementById('disconnect-banner');
      const txt = document.getElementById('disconnect-banner-text');
      if (txt) txt.textContent = '与 Jetson 控制台连接中断，正在自动重连...';
      if (banner) banner.classList.remove('hidden');
    }
  }
}

// WASD + Space keyboard teleop in Tab 1 (Mapping) with throttle & debounce
function isEditableElement(el) {
  if (!el) return false;
  const tag = (el.tagName || '').toUpperCase();
  if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return true;
  return !!el.isContentEditable;
}

function isMappingTabActive() {
  const tab = document.getElementById('tab-mapping');
  return !!(tab && tab.classList.contains('active'));
}

function resetTeleopHint() {
  const hint = document.getElementById('teleop-key-hint');
  if (hint) hint.textContent = '键盘: W/A/S/D · Space 急停';
}

function sendThrottledKeyTeleop(vx, wz, forceImmediate = false) {
  const cmdKey = `${vx},${wz}`;
  const now = Date.now();
  if (!forceImmediate && cmdKey === lastTeleopCmd && now - lastTeleopSentTs < 150) {
    return;
  }
  lastTeleopSentTs = now;
  lastTeleopCmd = cmdKey;
  teleop(vx, wz);
}

const KEY_TELEOP_MAP = {
  w: { vx: 0.45, wz: 0, label: 'W 前进' },
  s: { vx: -0.35, wz: 0, label: 'S 后退' },
  a: { vx: 0, wz: 0.9, label: 'A 左转' },
  d: { vx: 0, wz: -0.9, label: 'D 右转' },
};

document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape') {
    const modal = document.getElementById('hw-log-modal');
    if (modal && !modal.classList.contains('hidden')) {
      closeHwLogs();
      return;
    }
  }
  if (!isMappingTabActive() || isEditableElement(e.target) || e.ctrlKey || e.metaKey || e.altKey) {
    return;
  }
  const modal = document.getElementById('hw-log-modal');
  if (modal && !modal.classList.contains('hidden')) return;

  if (e.code === 'Space' || e.key === ' ') {
    e.preventDefault();
    activeTeleopKeys.clear();
    clearTimeout(keyupStopTimer);
    sendThrottledKeyTeleop(0, 0, true);
    const hint = document.getElementById('teleop-key-hint');
    if (hint) hint.textContent = '键盘遥控: Space 急停';
    return;
  }

  const key = (e.key || '').toLowerCase();
  const cmd = KEY_TELEOP_MAP[key];
  if (!cmd) return;
  e.preventDefault();
  clearTimeout(keyupStopTimer);
  activeTeleopKeys.add(key);
  sendThrottledKeyTeleop(cmd.vx, cmd.wz, false);
  const hint = document.getElementById('teleop-key-hint');
  if (hint) hint.textContent = `键盘遥控: ${cmd.label}`;
});

document.addEventListener('keyup', (e) => {
  const key = (e.key || '').toLowerCase();
  if (!KEY_TELEOP_MAP[key]) return;
  activeTeleopKeys.delete(key);
  if (activeTeleopKeys.size === 0 && isMappingTabActive()) {
    clearTimeout(keyupStopTimer);
    keyupStopTimer = setTimeout(() => {
      sendThrottledKeyTeleop(0, 0, true);
      resetTeleopHint();
    }, 80);
  }
});

window.addEventListener('blur', () => {
  if (activeTeleopKeys.size > 0) {
    activeTeleopKeys.clear();
    clearTimeout(keyupStopTimer);
    sendThrottledKeyTeleop(0, 0, true);
    resetTeleopHint();
  }
});

savedMapImg.onload = drawAllCanvases;
liveMapImg.onload = () => { liveMapLoaded = true; drawAllCanvases(); };
if (location.hash === '#navigation') switchTab('navigation');
else if (location.hash === '#faces') switchTab('faces');
else if (location.hash === '#hardware') switchTab('hardware');
refreshMaps();
refreshFaces();
refreshSavedRoutes();
loadHwConfig();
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
