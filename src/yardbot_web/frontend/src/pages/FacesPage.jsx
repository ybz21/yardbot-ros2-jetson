import React, { useEffect, useState } from 'react';
import { apiRequest, apiUrl } from '../api.js';

export default function FacesPage({ showToast }) {
  const [faces, setFaces] = useState([]);
  const [name, setName] = useState('');
  const [greeting, setGreeting] = useState('');
  const [uploadB64, setUploadB64] = useState('');
  const [snapTick, setSnapTick] = useState(Date.now());

  const refreshFaces = async () => {
    const d = await apiRequest('/faces');
    setFaces(d.faces || []);
  };

  useEffect(() => {
    refreshFaces();
  }, []);

  const onFileChange = (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => setUploadB64(String(reader.result || ''));
    reader.readAsDataURL(file);
  };

  const enrollUpload = async () => {
    if (!name.trim()) return showToast('请先输入姓名');
    if (!uploadB64) return showToast('请先选择一张正面人像照片');
    const res = await apiRequest('/faces/enroll', 'POST', {
      name: name.trim(),
      greeting: greeting.trim(),
      source: 'upload',
      image_base64: uploadB64,
    });
    if (res.ok) {
      showToast(`已成功录入熟人【${name.trim()}】并热更新至巡逻识别库`);
      setName(''); setGreeting(''); setUploadB64('');
      setFaces(res.faces || []);
    } else {
      showToast(res.error || '录入失败');
    }
  };

  const enrollFromCamera = async () => {
    if (!name.trim()) return showToast('请先输入姓名');
    const res = await apiRequest('/faces/enroll', 'POST', {
      name: name.trim(),
      greeting: greeting.trim(),
      source: 'camera',
    });
    if (res.ok) {
      showToast(`已从机器人相机抓拍录入熟人【${name.trim()}】`);
      setName(''); setGreeting('');
      setFaces(res.faces || []);
    } else {
      showToast(res.error || '抓拍失败');
    }
  };

  const deleteFace = async (key) => {
    const res = await apiRequest(`/faces/${encodeURIComponent(key)}`, 'DELETE');
    if (res.ok) {
      showToast('已删除熟人记录');
      setFaces(res.faces || []);
    }
  };

  return (
    <div className="grid-faces">
      <div className="panel">
        <div className="panel-hdr"><span>录入新熟人（即时热更新至巡逻识别库）</span></div>
        <div className="form-group">
          <label>姓名</label>
          <input type="text" value={name} onChange={(e) => setName(e.target.value)} placeholder="例如：老王 / 妈妈 / 张工" />
        </div>
        <div className="form-group">
          <label>自定义打招呼问候语</label>
          <input type="text" value={greeting} onChange={(e) => setGreeting(e.target.value)} placeholder="例如：你好，老王！欢迎回家！" />
        </div>
        <div className="form-group">
          <label>方式 A：上传正面人像照片</label>
          <input type="file" accept="image/*" onChange={onFileChange} />
          {uploadB64 && (
            <div className="preview-box">
              <img src={uploadB64} alt="preview" />
            </div>
          )}
          <button className="btn btn-primary full-w" onClick={enrollUpload}>上传照片并录入熟人库</button>
        </div>

        <div className="divider">或</div>

        <div className="form-group">
          <label>方式 B：从机器人前置相机实时抓拍录入</label>
          <img className="cam-view" src={`${apiUrl('/camera/snapshot.jpg')}?t=${snapTick}`} alt="Camera Snapshot" />
          <div className="btn-row" style={{ marginTop: 8 }}>
            <button className="btn btn-outline" onClick={() => setSnapTick(Date.now())}>刷新抓拍预览</button>
            <button className="btn btn-success" onClick={enrollFromCamera}>抓拍当前画面并录入</button>
          </div>
        </div>
      </div>

      <div className="panel">
        <div className="panel-hdr">
          <span>已录入熟人底库</span>
          <button className="btn-sm" onClick={refreshFaces}>刷新</button>
        </div>
        <div className="faces-gallery">
          {faces.length === 0 ? (
            <div className="mono">暂无熟人人脸，请在左侧上传或抓拍录入。</div>
          ) : faces.map((f) => (
            <div className="face-card" key={f.key}>
              <img src={f.image_url} alt={f.name} />
              <div className="face-info">
                <h4>{f.name}</h4>
                <p>{f.greeting}</p>
                <div className="face-meta">
                  <span>{f.created_at || ''}</span>
                  <button className="btn-sm" onClick={() => deleteFace(f.key)}>删除</button>
                </div>
              </div>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}
