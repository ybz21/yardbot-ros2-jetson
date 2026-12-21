import React, { useEffect, useState } from 'react';
import MjpegStream from '../components/MjpegStream.jsx';
import { apiRequest, apiUrl, copyToClipboard } from '../api.js';

export default function HardwarePage({ onOpenLogs, showToast }) {
  const [sniff, setSniff] = useState({ cameras: [], lidars: [], chassis: [], usb_devices: [], extra_sensors: {}, running: {} });
  const [camType, setCamType] = useState('usb_v4l2');
  const [camDev, setCamDev] = useState('/dev/video0');
  const [camRtsp, setCamRtsp] = useState('');
  const [camCsiId, setCamCsiId] = useState('0');
  const [camFlip, setCamFlip] = useState('0');
  const [camRes, setCamRes] = useState('640x480');
  const [lidarPort, setLidarPort] = useState('/dev/ttyUSB0');
  const [lidarBrand, setLidarBrand] = useState('rplidar');
  const [lidarBaud, setLidarBaud] = useState('115200');
  const [chassisPort, setChassisPort] = useState('/dev/ttyTHS0');
  const [chassisProto, setChassisProto] = useState('uart');
  const [diffStatus, setDiffStatus] = useState('提示：不知道哪个口是雷达/底盘？先点 ①，再插上线，再点 ② 即可高亮标出！');
  const [diffResult, setDiffResult] = useState(null);
  const [verifyResult, setVerifyResult] = useState(null);
  const [verifying, setVerifying] = useState(false);

  const applyConfigObj = (cfg) => {
    if (!cfg) return;
    if (cfg.camera) {
      if (cfg.camera.camera_type) setCamType(cfg.camera.camera_type);
      if (cfg.camera.device) setCamDev(cfg.camera.device);
      if (cfg.camera.rtsp_url !== undefined) setCamRtsp(cfg.camera.rtsp_url);
      if (cfg.camera.sensor_id !== undefined) setCamCsiId(String(cfg.camera.sensor_id));
      if (cfg.camera.flip_method !== undefined) setCamFlip(String(cfg.camera.flip_method));
      if (cfg.camera.width && cfg.camera.height) setCamRes(`${cfg.camera.width}x${cfg.camera.height}`);
    }
    if (cfg.lidar) {
      if (cfg.lidar.port) setLidarPort(cfg.lidar.port);
      if (cfg.lidar.brand) setLidarBrand(cfg.lidar.brand);
      if (cfg.lidar.baudrate) setLidarBaud(String(cfg.lidar.baudrate));
    }
    if (cfg.chassis) {
      if (cfg.chassis.port) setChassisPort(cfg.chassis.port);
      if (cfg.chassis.protocol) setChassisProto(cfg.chassis.protocol);
    }
  };

  const sniffHardware = async (quiet = false) => {
    const d = await apiRequest('/hardware/sniff');
    setSniff(d);
    if (!quiet) {
      showToast(`硬件嗅探完成：摄像头 ${(d.cameras || []).length} · 雷达串口 ${(d.lidars || []).length} · 底盘接口 ${(d.chassis || []).length}`);
    }
  };

  useEffect(() => {
    apiRequest('/hardware/config').then((d) => {
      if (d?.config) applyConfigObj(d.config);
    });
    sniffHardware(true);
  }, []);

  const getFormPayload = () => {
    const [w, h] = camRes.split('x').map(Number);
    return {
      camera: {
        enabled: true,
        camera_type: camType,
        device: camDev,
        rtsp_url: camRtsp,
        sensor_id: Number(camCsiId) || 0,
        flip_method: Number(camFlip) || 0,
        width: w || 640,
        height: h || 480,
        fps: 15,
      },
      lidar: { enabled: true, port: lidarPort, brand: lidarBrand, baudrate: Number(lidarBaud) || 115200 },
      chassis: { enabled: true, port: chassisPort, protocol: chassisProto, baudrate: 115200 },
    };
  };

  const startHw = async (target) => {
    const form = getFormPayload();
    const res = await apiRequest('/hardware/start', 'POST', { target, ...form[target] });
    showToast(res.message || '操作已发送');
    sniffHardware(true);
  };

  const stopHw = async (target) => {
    const res = await apiRequest('/hardware/stop', 'POST', { target });
    showToast(res.message || '已停止');
    sniffHardware(true);
  };

  const bringupAll = async () => {
    const res = await apiRequest('/hardware/bringup_all', 'POST', getFormPayload());
    showToast(res.message || '已一键启动全部真机驱动');
    sniffHardware(true);
  };

  const stopAll = async () => {
    const res = await apiRequest('/hardware/stop_all', 'POST', {});
    showToast(res.message || '已停止全部真机驱动');
    sniffHardware(true);
  };

  const autoApply = async () => {
    const res = await apiRequest('/hardware/auto_apply', 'POST', {});
    if (res.config) applyConfigObj(res.config);
    showToast(res.message || '已尝试自动填入推荐配置');
  };

  const captureBaseline = async () => {
    const res = await apiRequest('/hardware/diff/baseline', 'POST', {});
    setDiffStatus(`已记录插线前快照 (${res.timestamp || '刚刚'}) — 现在请插上你的传感器，然后点「② 插线后找新设备」`);
    setDiffResult(null);
    showToast('已记录插线前设备快照，现在请插入传感器');
  };

  const compareDiff = async () => {
    const res = await apiRequest('/hardware/diff/compare', 'POST', {});
    if (!res.ok) return showToast(res.error || '请先点击「① 插线前拍快照」');
    setDiffStatus(res.diff?.summary || '对比完成');
    setDiffResult(res.diff || { added: [], summary: '' });
    if (res.after) setSniff((prev) => ({ ...prev, ...res.after }));
    showToast(res.diff?.summary || '插拔对比完成');
  };

  const bindDevice = (role, dev) => {
    if (role === 'camera') setCamDev(dev);
    if (role === 'lidar') setLidarPort(dev);
    if (role === 'chassis') {
      setChassisPort(dev);
      if (String(dev).startsWith('can')) setChassisProto('can');
    }
    showToast(`已将 ${dev} 填入对应驱动端口`);
  };

  const copyAiPrompt = async () => {
    const res = await apiRequest('/hardware/ai_prompt');
    if (!res?.prompt) return showToast('生成 AI 诊断包失败');
    const ok = await copyToClipboard(res.prompt);
    showToast(ok ? '已复制 AI 硬件诊断包！直接粘贴给 Cursor / ChatGPT 即可帮你对接' : '复制失败');
  };

  const verifyHardware = async () => {
    setVerifying(true);
    try {
      const res = await apiRequest('/hardware/verify');
      setVerifyResult(res);
      if (res.ok === false && !Array.isArray(res.items)) {
        showToast(res.error || '真机联调验收请求失败');
      } else {
        showToast(res.summary || '真机联调验收完成');
      }
    } finally {
      setVerifying(false);
    }
  };

  const teleopPulse = (vx, wz) => {
    apiRequest('/teleop', 'POST', { vx, wz });
    setTimeout(() => apiRequest('/teleop', 'POST', { vx: 0, wz: 0 }), 650);
  };

  const cams = sniff.cameras || [];
  const lidars = sniff.lidars || [];
  const chassis = sniff.chassis || [];
  const usb = sniff.usb_devices || [];
  const extra = sniff.extra_sensors || {};
  const run = sniff.running || {};
  const unreadable = [...cams, ...lidars, ...chassis].filter((x) => x && x.readable === false);

  const camOptions = Array.from(new Set([camDev, ...cams.map((c) => c.device)]));
  const lidarOptions = Array.from(new Set([lidarPort, ...lidars.map((l) => l.device)]));
  const chassisOptions = Array.from(new Set([chassisPort, ...chassis.map((c) => c.device)]));

  return (
    <div>
      <div className="panel" style={{ marginBottom: 14 }}>
        <div className="panel-hdr">
          <span>万能传感器探测与真实硬件接入中心（摄像头 · 激光雷达 · 底盘 · USB/I2C/音频/网口）</span>
          <div className="btn-row" style={{ marginBottom: 0 }}>
            <button className="btn btn-primary" onClick={() => sniffHardware(false)}>一键万能探测</button>
            <button className="btn btn-outline" onClick={autoApply}>自动填入推荐配置</button>
            <button className="btn btn-verify" onClick={verifyHardware} disabled={verifying}>
              {verifying ? '验收中...' : '✅ 联调验收'}
            </button>
            <button className="btn btn-success" onClick={bringupAll}>一键启动全部真机驱动</button>
            <button className="btn btn-danger" onClick={stopAll}>全部停止</button>
          </div>
        </div>
        <p className="mono">
          不懂 Linux 串口号也没关系：直接把传感器插到 Jetson 上，点「一键万能探测」或用下方「插拔识别向导」自动找出新插的设备；需要二次改驱动时点「复制 AI 诊断包」直接粘贴给 Cursor / ChatGPT 即可。
        </p>
        <div className="vibe-wizard-bar">
          <span className="vibe-badge">小白 / Vibe Coder 快捷向导</span>
          <button className="btn btn-outline btn-sm" onClick={captureBaseline}>① 插线前拍快照</button>
          <button className="btn btn-primary btn-sm" onClick={compareDiff}>② 插线后找新设备</button>
          <button className="btn btn-outline btn-sm" onClick={copyAiPrompt}>📋 复制 AI 助手诊断包</button>
          <span className="mono">{diffStatus}</span>
        </div>
        {diffResult && (
          <div className="hw-diff-box">
            <div><b>{diffResult.added?.length ? '✅ ' : ''}{diffResult.summary}</b></div>
            {(diffResult.added || []).map((item, idx) => (
              <div className="hw-diff-item" key={idx}>
                <div><b>{item.device}</b> — {item.role_guess} <span className="mono">({item.label})</span></div>
                {item.kind !== 'usb' && (
                  <div className="btn-row" style={{ margin: 0 }}>
                    <button className="btn btn-outline btn-sm" onClick={() => bindDevice('camera', item.device)}>设为摄像头</button>
                    <button className="btn btn-outline btn-sm" onClick={() => bindDevice('lidar', item.device)}>设为雷达</button>
                    <button className="btn btn-outline btn-sm" onClick={() => bindDevice('chassis', item.device)}>设为底盘</button>
                  </div>
                )}
              </div>
            ))}
          </div>
        )}

        {verifyResult && (
          <div className="hw-verify-panel">
            <div className="hw-verify-top">
              <div className="hw-verify-title">
                <span>✅ 真机联调验收报告</span>
                {verifyResult.mode && <span className="mini-pill on">模式: {verifyResult.mode}</span>}
                {verifyResult.summary && <span className="mono">{verifyResult.summary}</span>}
              </div>
              <div className="view-actions">
                <button type="button" className="btn-sm" onClick={verifyHardware} disabled={verifying}>
                  {verifying ? '复检中...' : '重新验收'}
                </button>
                <button type="button" className="btn-sm" onClick={() => setVerifyResult(null)}>收起</button>
              </div>
            </div>

            <div className="hw-verify-readiness">
              <div className={`hw-verify-summary-card ${verifyResult.ready_for_mapping ? 'ok' : 'warn'}`}>
                <div className="hw-verify-card-hdr">
                  <span>🗺️ 可建图状态</span>
                  <span className={`status-badge ${verifyResult.ready_for_mapping ? 'ok' : 'warn'}`}>
                    {verifyResult.ready_for_mapping ? '✅ 可建图' : '⚠️ 暂未就绪'}
                  </span>
                </div>
                <div className="mono">
                  {verifyResult.ready_for_mapping
                    ? '激光雷达与里程计链路就绪，可直接进入「建图」页扫描院子。'
                    : '请根据下方黄色待处理项完成驱动启动或设备检查。'}
                </div>
              </div>
              <div className={`hw-verify-summary-card ${verifyResult.ready_for_navigation ? 'ok' : 'warn'}`}>
                <div className="hw-verify-card-hdr">
                  <span>🧭 可导航状态</span>
                  <span className={`status-badge ${verifyResult.ready_for_navigation ? 'ok' : 'warn'}`}>
                    {verifyResult.ready_for_navigation ? '✅ 可导航' : '⚠️ 暂未就绪'}
                  </span>
                </div>
                <div className="mono">
                  {verifyResult.ready_for_navigation
                    ? 'Nav2 巡逻所需传感器与底盘链路均已通过，可开始自主导航。'
                    : '请先确保建图地图、底盘、雷达与摄像头检查全部通过。'}
                </div>
              </div>
            </div>

            <div className="hw-verify-items">
              {(verifyResult.items || []).map((item, idx) => (
                <div className={`hw-verify-item ${item.ok ? 'ok' : 'warn'}`} key={item.id || idx}>
                  <div className="hw-verify-item-hdr">
                    <span className="hw-verify-item-name">{item.ok ? '✅' : '⚠️'} {item.name}</span>
                    <span className={`status-badge ${item.ok ? 'ok' : 'warn'}`}>
                      {item.ok ? '通过' : '待处理'}
                    </span>
                  </div>
                  {item.detail && <div className="hw-verify-item-detail">{item.detail}</div>}
                  {item.action_hint && (
                    <div className="hw-verify-hint">下一步：{item.action_hint}</div>
                  )}
                </div>
              ))}
            </div>
          </div>
        )}
      </div>

      <div className="grid-hw">
        <div className="panel">
          <div className="panel-hdr">
            <span>1. 真实摄像头接入（/camera/image_raw）</span>
            <span className={`hw-pill ${run.camera ? 'on' : ''}`}>{run.camera ? '运行中' : '未启动'}</span>
          </div>
          <div className="hw-list">
            {cams.length ? cams.map((c) => (
              <div key={c.device} className={`hw-item ${c.readable ? '' : 'warn'}`}>
                <b>{c.device}</b> — {c.name}<br />
                <span className="mono">{c.role_guess ? `${c.role_guess} · ` : ''}{c.status}</span>
              </div>
            )) : <div className="mono">未嗅探到 /dev/video* 物理摄像头</div>}
          </div>
          <div className="form-row" style={{ margin: '8px 0' }}>
            <select value={camType} onChange={(e) => setCamType(e.target.value)}>
              <option value="usb_v4l2">USB 免驱摄像头 (V4L2)</option>
              <option value="jetson_csi">Jetson MIPI CSI (IMX219/477)</option>
              <option value="rtsp">网络 IP / 手机 RTSP 摄像头</option>
              <option value="realsense">Intel RealSense (D435/D455)</option>
              <option value="orbbec">奥比中光 Orbbec (Astra/Gemini)</option>
            </select>
            <select value={camRes} onChange={(e) => setCamRes(e.target.value)} style={{ maxWidth: 115 }}>
              <option value="640x480">640×480</option>
              <option value="1280x720">1280×720</option>
            </select>
          </div>
          {camType === 'rtsp' ? (
            <div className="form-row" style={{ marginBottom: 8 }}>
              <input
                type="text"
                value={camRtsp}
                onChange={(e) => setCamRtsp(e.target.value)}
                placeholder="rtsp://admin:123456@192.168.1.100:554/h264"
              />
            </div>
          ) : camType === 'jetson_csi' ? (
            <div className="form-row" style={{ marginBottom: 8 }}>
              <select value={camCsiId} onChange={(e) => setCamCsiId(e.target.value)}>
                <option value="0">CSI 接口 0 (CAM0)</option>
                <option value="1">CSI 接口 1 (CAM1)</option>
              </select>
              <select value={camFlip} onChange={(e) => setCamFlip(e.target.value)}>
                <option value="0">画面正常 (0°)</option>
                <option value="2">倒装旋转 (180°)</option>
              </select>
            </div>
          ) : (
            <div className="form-row" style={{ marginBottom: 8 }}>
              <select value={camDev} onChange={(e) => setCamDev(e.target.value)}>
                {camOptions.map((d) => <option key={d} value={d}>{d}</option>)}
              </select>
            </div>
          )}
          <div className="btn-row">
            <button className="btn btn-success" onClick={() => startHw('camera')}>启动摄像头驱动</button>
            <button className="btn btn-outline" onClick={() => stopHw('camera')}>停止</button>
            <button className="btn btn-outline" onClick={() => onOpenLogs('camera')}>查看日志</button>
          </div>
          <div style={{ marginTop: 10 }}>
            <div className="mono" style={{ marginBottom: 4 }}>实时摄像头画面（MJPEG 连续流，支持真机 / 仿真自动切换，含人脸识别框）</div>
            <MjpegStream
              className="cam-view"
              src={apiUrl('/stream/camera')}
              alt="Live Camera Feed"
              fallbackText="摄像头视频流未就绪（请点击上方「启动摄像头驱动」）"
            />
          </div>
        </div>

        <div className="panel">
          <div className="panel-hdr">
            <span>2. 真实激光雷达接入（/scan）</span>
            <span className={`hw-pill ${run.lidar ? 'on' : ''}`}>{run.lidar ? '运行中' : '未启动'}</span>
          </div>
          <div className="hw-list">
            {lidars.length ? lidars.map((l) => (
              <div key={l.device} className={`hw-item ${l.readable ? '' : 'warn'}`}>
                <b>{l.device}</b> — {l.info}<br />
                <span className="mono">{l.role_guess ? `${l.role_guess} · ` : ''}{l.status}</span>
              </div>
            )) : <div className="mono">未嗅探到 /dev/ttyUSB* 或 /dev/rplidar* 雷达串口</div>}
          </div>
          <div className="form-row" style={{ margin: '8px 0' }}>
            <select value={lidarPort} onChange={(e) => setLidarPort(e.target.value)}>
              {lidarOptions.map((d) => <option key={d} value={d}>{d}</option>)}
            </select>
            <select
              value={lidarBrand}
              onChange={(e) => {
                const b = e.target.value;
                setLidarBrand(b);
                if (b === 'lds01' || b === 'ldlidar') setLidarBaud('230400');
                else if (b === 'ydlidar') setLidarBaud('128000');
                else setLidarBaud('115200');
              }}
              style={{ maxWidth: 180 }}
            >
              <option value="rplidar">思岚 RPLIDAR (已预装)</option>
              <option value="lds01">小米/LDS-01 (已预装)</option>
              <option value="hokuyo">北阳 Hokuyo (已预装)</option>
              <option value="ldlidar">乐动 LD19 / LD06</option>
              <option value="ydlidar">YDLIDAR X2 / X4</option>
              <option value="custom">自定义串口</option>
            </select>
          </div>
          <div className="form-row" style={{ marginBottom: 8 }}>
            <select value={lidarBaud} onChange={(e) => setLidarBaud(e.target.value)}>
              <option value="115200">波特率 115200 (A1/A2/Hokuyo)</option>
              <option value="128000">波特率 128000 (YDLIDAR X4)</option>
              <option value="230400">波特率 230400 (LDS-01/LD19/LD06)</option>
              <option value="256000">波特率 256000 (RPLIDAR A2M12/S2)</option>
              <option value="460800">波特率 460800 (RPLIDAR C1)</option>
            </select>
          </div>
          <div className="btn-row">
            <button className="btn btn-success" onClick={() => startHw('lidar')}>启动雷达驱动</button>
            <button className="btn btn-outline" onClick={() => stopHw('lidar')}>停止</button>
            <button className="btn btn-outline" onClick={() => onOpenLogs('lidar')}>查看日志</button>
          </div>
          <p className="mono" style={{ marginTop: 10, lineHeight: 1.5 }}>
            驱动代码：<code>src/hardware_drivers/lidar_driver.py</code><br />
            原生支持思岚 / 小米 LDS-01 / Hokuyo / 乐动 LD19 / YDLIDAR，统一发布 <code>/scan</code>。
          </p>
        </div>

        <div className="panel">
          <div className="panel-hdr">
            <span>3. 真实车身底盘控制（/cmd_vel ↔ /odom）</span>
            <span className={`hw-pill ${run.chassis ? 'on' : ''}`}>{run.chassis ? '运行中' : '未启动'}</span>
          </div>
          <div className="hw-list">
            {chassis.length ? chassis.map((c) => (
              <div key={c.device} className={`hw-item ${c.readable ? '' : 'warn'}`}>
                <b>{c.device}</b> [{c.type}] — {c.info}<br />
                <span className="mono">{c.role_guess ? `${c.role_guess} · ` : ''}{c.status}</span>
              </div>
            )) : <div className="mono">未嗅探到 CAN / UART 底盘接口</div>}
          </div>
          <div className="form-row" style={{ margin: '8px 0' }}>
            <select value={chassisPort} onChange={(e) => setChassisPort(e.target.value)}>
              {chassisOptions.map((d) => <option key={d} value={d}>{d}</option>)}
            </select>
            <select value={chassisProto} onChange={(e) => setChassisProto(e.target.value)} style={{ maxWidth: 150 }}>
              <option value="uart">串口 UART 协议</option>
              <option value="can">SocketCAN (can0)</option>
              <option value="bench_mock">无下位机联调模式</option>
            </select>
          </div>
          <div className="btn-row">
            <button className="btn btn-success" onClick={() => startHw('chassis')}>启动底盘驱动</button>
            <button className="btn btn-outline" onClick={() => stopHw('chassis')}>停止</button>
            <button className="btn btn-outline" onClick={() => onOpenLogs('chassis')}>查看日志</button>
          </div>
          <div className="btn-row" style={{ marginTop: 8 }}>
            <button className="btn btn-outline" onClick={() => teleopPulse(0.25, 0)}>点动前进</button>
            <button className="btn btn-outline" onClick={() => teleopPulse(0, 0.6)}>点动左转</button>
            <button className="btn btn-danger" onClick={() => apiRequest('/teleop', 'POST', { vx: 0, wz: 0 })}>急停</button>
          </div>
        </div>
      </div>

      <div className="panel" style={{ marginTop: 14 }}>
        <div className="panel-hdr">
          <span>全总线万能探测视图（USB 设备指纹 · 音频/语音播报 · I2C 传感器 · 网口雷达/RTSP · GPIO/SPI）</span>
          <span className="mono">
            USB 外设 {usb.length} · 音频 {(extra.audio || []).length} · 网口 {(extra.network || []).length} · I2C {(extra.i2c || []).length} · GPIO/SPI {(extra.gpio_spi || []).length}
          </span>
        </div>
        <div className="grid-universal">
          <div>
            <div className="uni-title">🔌 全部 USB 外设指纹</div>
            <div className="hw-list">
              {usb.length ? usb.map((u, i) => (
                <div className="hw-item" key={i}><b>{u.vid_pid}</b> — {u.product}<br /><span className="mono">{u.role_guess}</span></div>
              )) : <div className="mono">暂未检测到外部 USB 传感器</div>}
            </div>
          </div>
          <div>
            <div className="uni-title">🔊 音频 / 语音播报 &amp; 🌐 网口（Livox/RTSP）</div>
            <div className="hw-list">
              {(extra.audio || []).map((a, i) => (
                <div className="hw-item" key={`a-${i}`}><b>🔊 {a.device}</b> — {a.info}<br /><span className="mono">{a.role_guess}</span></div>
              ))}
              {(extra.network || []).map((n, i) => (
                <div className="hw-item" key={`n-${i}`}><b>🌐 {n.device}</b> ({n.ip})<br /><span className="mono">{n.role_guess}</span></div>
              ))}
              {!(extra.audio || []).length && !(extra.network || []).length && <div className="mono">未检测到音频或活动网口</div>}
            </div>
          </div>
          <div>
            <div className="uni-title">🧭 I2C 传感器（IMU/舵机板）&amp; GPIO/SPI</div>
            <div className="hw-list">
              {(extra.i2c || []).slice(0, 8).map((item, i) => (
                <div className="hw-item" key={`i-${i}`}><b>{item.device}</b> [{item.type}]<br /><span className="mono">{item.info}</span></div>
              ))}
              {(extra.gpio_spi || []).slice(0, 4).map((g, i) => (
                <div className="hw-item" key={`g-${i}`}><b>{g.device}</b> [{g.type}]<br /><span className="mono">{g.info}</span></div>
              ))}
              {!(extra.i2c || []).length && !(extra.gpio_spi || []).length && <div className="mono">未检测到 I2C / GPIO 设备</div>}
            </div>
          </div>
        </div>
      </div>

      {unreadable.length > 0 && (
        <div className="hw-perm-banner">
          <div className="hw-perm-info">
            <b>检测到部分硬件设备无读取权限（readable = false）：</b>
            <span className="mono"> {unreadable.map((u) => u.device).join(', ')}</span>
            <div className="hw-perm-cmd-row">
              <span className="mono">修复权限命令：</span>
              <code>sudo usermod -aG dialout,video $USER</code>
              <button
                className="btn btn-outline btn-sm"
                onClick={async () => {
                  await copyToClipboard('sudo usermod -aG dialout,video $USER');
                  showToast('已复制权限修复命令，执行后请重新登录生效');
                }}
              >
                一键复制
              </button>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}
