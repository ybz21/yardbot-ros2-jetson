import React, { useEffect, useRef } from 'react';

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
  const { scale } = getTransform(canvas, meta);
  const stepPx = (1.0 / meta.resolution) * scale;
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
    ctx.strokeStyle = '#f85149'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(gx0, gy0); ctx.lineTo(gx0 + 26, gy0); ctx.stroke();
    ctx.strokeStyle = '#3fb950';
    ctx.beginPath(); ctx.moveTo(gx0, gy0); ctx.lineTo(gx0, gy0 - 26); ctx.stroke();
  }
}

export default function MapCanvas({
  appState,
  savedMapUrl,
  savedMapMeta,
  liveMapUrl,
  liveMapMeta,
  showWaypoints = false,
  waypoints = [],
  onAddWaypoint = null,
}) {
  const canvasRef = useRef(null);
  const savedImgRef = useRef(new Image());
  const liveImgRef = useRef(new Image());
  const savedLoadedRef = useRef(false);
  const liveLoadedRef = useRef(false);

  useEffect(() => {
    if (!savedMapUrl) return;
    const img = savedImgRef.current;
    img.onload = () => { savedLoadedRef.current = true; };
    img.src = savedMapUrl;
  }, [savedMapUrl]);

  useEffect(() => {
    if (!liveMapUrl) return;
    const img = liveImgRef.current;
    img.onload = () => { liveLoadedRef.current = true; };
    img.src = liveMapUrl;
  }, [liveMapUrl]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = '#0c121d';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    const isMappingMode = !showWaypoints && appState?.active_stack === 'mapping';
    const meta = isMappingMode && liveMapMeta ? liveMapMeta : savedMapMeta;
    const img = isMappingMode ? liveImgRef.current : savedImgRef.current;
    const imgReady = isMappingMode ? liveLoadedRef.current : savedLoadedRef.current;

    if (isMappingMode) {
      drawRvizGrid(ctx, canvas, meta);
    }

    if (imgReady && img.naturalWidth > 0) {
      const { scale, ox, oy, mw, mh } = getTransform(canvas, meta);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(img, ox, oy, mw * scale, mh * scale);
      ctx.strokeStyle = isMappingMode ? '#3fb950' : '#2f4565';
      ctx.lineWidth = isMappingMode ? 2 : 1.5;
      ctx.strokeRect(ox, oy, mw * scale, mh * scale);
    } else if (isMappingMode) {
      ctx.fillStyle = '#79c0ff';
      ctx.font = 'bold 16px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('正在启动 Gazebo 仿真 + slam_toolbox...', canvas.width / 2, canvas.height / 2 - 12);
      ctx.fillStyle = '#8b9db5';
      ctx.font = '13px sans-serif';
      ctx.fillText('约 8~15 秒后收到首帧 /scan 与 /map，实时地图将从空白逐步生长', canvas.width / 2, canvas.height / 2 + 16);
    }

    if (appState) {
      // Trajectory trail
      if (appState.trail?.length > 1) {
        ctx.strokeStyle = '#3fb950';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        appState.trail.forEach((pt, i) => {
          const [x, y] = worldToCanvas(pt[0], pt[1], canvas, meta);
          if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        });
        ctx.stroke();
      }

      // Global plan
      if (appState.global_plan?.length > 1) {
        ctx.strokeStyle = '#f2cc60';
        ctx.lineWidth = 3;
        ctx.beginPath();
        appState.global_plan.forEach((pt, i) => {
          const [x, y] = worldToCanvas(pt[0], pt[1], canvas, meta);
          if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        });
        ctx.stroke();
      }

      // Wandering cats
      if (appState.cats?.length) {
        for (const cat of appState.cats) {
          const [cx, cy] = worldToCanvas(cat.x, cat.y, canvas, meta);
          ctx.fillStyle = cat.name === 'cat_orange' ? '#f59e0b' : (cat.name === 'cat_calico' ? '#ec4899' : '#94a3b8');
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

      // 360-degree LaserScan rays + hits
      if (appState.scan_points?.length) {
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

    // Waypoints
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
    if (appState?.robot_pose) {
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
  }, [appState, savedMapUrl, savedMapMeta, liveMapUrl, liveMapMeta, showWaypoints, waypoints]);

  const handleClick = (e) => {
    if (!showWaypoints || !onAddWaypoint) return;
    const canvas = canvasRef.current;
    const rect = canvas.getBoundingClientRect();
    const cx = (e.clientX - rect.left) * (canvas.width / rect.width);
    const cy = (e.clientY - rect.top) * (canvas.height / rect.height);
    const [wx, wy] = canvasToWorld(cx, cy, canvas, savedMapMeta);
    onAddWaypoint(wx, wy);
  };

  return (
    <canvas
      ref={canvasRef}
      width={720}
      height={540}
      className={showWaypoints ? 'clickable' : ''}
      onClick={handleClick}
    />
  );
}
