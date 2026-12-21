import React, { useEffect, useState } from 'react';

export default function MjpegStream({
  src,
  alt,
  className = 'feed-img',
  style,
  onClick,
  fallbackText = '视频流暂未就绪或已断开（等待仿真/摄像头输出）',
}) {
  const [failed, setFailed] = useState(false);
  const [retryKey, setRetryKey] = useState(0);

  useEffect(() => {
    setFailed(false);
  }, [src]);

  const effectiveSrc = retryKey > 0
    ? `${src}${src.includes('?') ? '&' : '?'}retry=${retryKey}`
    : src;

  if (failed) {
    return (
      <div className={`mjpeg-fallback ${className}`} style={style}>
        <div className="mjpeg-fallback-icon">📡</div>
        <div className="mjpeg-fallback-text">{fallbackText}</div>
        <button
          type="button"
          className="btn-sm"
          onClick={(e) => {
            e.stopPropagation();
            setFailed(false);
            setRetryKey((k) => k + 1);
          }}
        >
          🔄 重新连接视频流
        </button>
      </div>
    );
  }

  return (
    <img
      className={className}
      src={effectiveSrc}
      alt={alt}
      style={style}
      onClick={onClick}
      onError={() => setFailed(true)}
    />
  );
}
