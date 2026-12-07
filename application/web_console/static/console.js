'use strict';

const $ = id => document.getElementById(id);
const canvas = $('canvas');
const ctx = canvas.getContext('2d');
const clientId = Array.from(crypto.getRandomValues(new Uint8Array(12)), b => b.toString(16).padStart(2, '0')).join('');

const PHASE_TEXT = {
  idle: '未加载地图',
  loading: '正在加载地图与导航栈…',
  ready: '统一导航栈就绪',
  mapping_starting: '正在启动 BTC 建图…',
  continue_waiting_lock: '二次建图 · 等待 BTC 双锁定位',
  mapping: '正在建图',
  finalizing: '正在 GNC-LM 封版保存…',
  error: '发生错误',
};

const NAV_STARTUP_TEXT = {
  idle: '未启动',
  waiting_localization: '等待 BTC 定位锁定以激活 Nav2',
  waiting_service: '等待 Nav2 生命周期服务',
  starting: '正在激活 Nav2 节点…',
  ready: 'Nav2 已激活',
  failed: 'Nav2 启动失败',
};

let online = false;
let lastStateAt = 0;
let state = {phase: 'idle', mode: 'idle', nav_enabled: false, inputs: {phase: 'off'}};
let maps = [];
let viewMap = null;       // {id, name, version, revision, resolution, origin, free_thresh, negate, annotations, live}
let baseLayer = null;     // {canvas|img, width, height} (overview_map.png or live_preview.png)
let navGridLayer = null;  // {canvas, width, height, pixels} (nav_grid.pgm for optional overlay & free-cell check)
let loadingMapKey = null;
let mapsInFlight = false;
let liveMapInFlight = false;
let pollInFlight = false;
let liveSeq = null;
let lastLiveFetchAt = 0;
let cam = {x: 0, y: 0, scale: 40};
let dirty = false;
let selected = -1;
let tool = 'pan';         // pan | edit | point | polygon | approach
let draft = [];
let drag = null;
let arrow = null;
let popoverCtx = null;
let agentActive = null;
let agentSending = false;
let activeTab = 'control';
let travOverlay = null;   // {img, meta}
let travInFlight = false;
let travTimer = null;
let camPreviewOpen = false;
let camPreviewTimer = null;
let camPreviewInFlight = false;
let lastSeenMapSig = '';
let speedSynced = false;

function say(text) {
  $('message').textContent = text || '';
}

async function api(path, method = 'GET', body) {
  const headers = {'X-Console-Client': clientId};
  if (body !== undefined) headers['Content-Type'] = 'application/json';
  const res = await fetch('/api/v1' + path, {
    method,
    headers,
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const text = await res.text();
  let data = {};
  try { data = text ? JSON.parse(text) : {}; } catch (_) {}
  if (!res.ok) throw new Error(data.message || `HTTP ${res.status}`);
  return data;
}

async function readImage(url) {
  const res = await fetch(url, {cache: 'no-store'});
  if (!res.ok) throw new Error(`读取地图图像失败 (${res.status})`);
  const blob = await res.blob();
  const img = await createImageBitmap(blob);
  return {img, width: img.width, height: img.height};
}

async function readPGM(url) {
  const res = await fetch(url, {cache: 'no-store'});
  if (!res.ok) throw new Error(`读取可通行栅格失败 (${res.status})`);
  const bytes = new Uint8Array(await res.arrayBuffer());
  let i = 0;
  const tokens = [];
  while (tokens.length < 4 && i < bytes.length) {
    while (i < bytes.length && bytes[i] <= 32) i++;
    if (bytes[i] === 35) { while (i < bytes.length && bytes[i] !== 10) i++; continue; }
    let start = i;
    while (i < bytes.length && bytes[i] > 32) i++;
    tokens.push(String.fromCharCode(...bytes.slice(start, i)));
  }
  if (tokens[0] !== 'P5') throw new Error('不支持的 PGM 格式');
  const width = Number(tokens[1]), height = Number(tokens[2]);
  const pixels = bytes.subarray(i + 1, i + 1 + width * height);
  const off = document.createElement('canvas');
  off.width = width;
  off.height = height;
  const octx = off.getContext('2d');
  const img = octx.createImageData(width, height);
  for (let p = 0; p < width * height; p++) {
    const v = pixels[p] ?? 205;
    const idx = p * 4;
    img.data[idx] = img.data[idx + 1] = img.data[idx + 2] = v;
    img.data[idx + 3] = 255;
  }
  octx.putImageData(img, 0, 0);
  return {canvas: off, width, height, pixels};
}

function isFreeWorld(x, y) {
  if (!viewMap || !navGridLayer || viewMap.live) return null;
  const [ox, oy, yaw] = viewMap.origin;
  const cell = viewMap.resolution;
  const dx = x - ox, dy = y - oy;
  const u = Math.floor((Math.cos(yaw) * dx + Math.sin(yaw) * dy) / cell);
  const v = navGridLayer.height - 1 - Math.floor((-Math.sin(yaw) * dx + Math.cos(yaw) * dy) / cell);
  if (u < 0 || u >= navGridLayer.width || v < 0 || v >= navGridLayer.height) return false;
  const level = navGridLayer.pixels[v * navGridLayer.width + u] / 255;
  const occ = viewMap.negate ? level : 1 - level;
  return occ < (viewMap.free_thresh ?? 0.25);
}

// ------------------------------------------------------------------
// Tabs & Overlays
// ------------------------------------------------------------------
function setAsideTab(name) {
  activeTab = name;
  document.querySelectorAll('.tab-btn').forEach(btn => {
    const active = btn.dataset.tab === name;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-selected', String(active));
  });
  document.querySelectorAll('aside section[data-tab-group]').forEach(sec => {
    sec.classList.toggle('tab-hidden', sec.dataset.tabGroup !== name);
  });
  $('map-toolbar').hidden = name !== 'edit' || !viewMap || !!viewMap.live;
}

document.querySelectorAll('.tab-btn').forEach(btn => {
  btn.onclick = () => setAsideTab(btn.dataset.tab);
});

function updateCamPreview() {
  const show = online && state.inputs?.phase === 'running';
  $('cam-preview').hidden = !show;
  $('cam-preview-body').hidden = !camPreviewOpen;
  $('cam-preview-toggle').textContent = camPreviewOpen ? '收起' : '展开';
  if (show && camPreviewOpen) {
    if (!camPreviewTimer) {
      fetchCamPreviewFrame();
      camPreviewTimer = setInterval(fetchCamPreviewFrame, 500);
    }
  } else if (camPreviewTimer) {
    clearInterval(camPreviewTimer);
    camPreviewTimer = null;
  }
}

async function fetchCamPreviewFrame() {
  if (camPreviewInFlight || !camPreviewOpen) return;
  camPreviewInFlight = true;
  try {
    const res = await fetch('/api/v1/camera/preview.jpg?t=' + Date.now(), {cache: 'no-store'});
    if (!res.ok) {
      $('cam-preview-img').hidden = true;
      $('cam-preview-empty').hidden = false;
      return;
    }
    const blob = await res.blob();
    const url = URL.createObjectURL(blob);
    const img = $('cam-preview-img');
    const old = img.dataset.blobUrl;
    img.src = url;
    img.dataset.blobUrl = url;
    img.hidden = false;
    $('cam-preview-empty').hidden = true;
    if (old) URL.revokeObjectURL(old);
  } catch (_) {}
  finally { camPreviewInFlight = false; }
}

$('cam-preview-toggle').onclick = () => {
  camPreviewOpen = !camPreviewOpen;
  updateCamPreview();
};

function clearTravOverlay() {
  travOverlay = null;
  if (travTimer) { clearInterval(travTimer); travTimer = null; }
}

function updateTravOverlay() {
  const want = online && $('layer-trav').checked && state.phase === 'ready' && !viewMap?.live;
  if (want) {
    if (!travTimer) {
      fetchTravFrame();
      travTimer = setInterval(fetchTravFrame, 500);
    }
  } else {
    clearTravOverlay();
  }
}

async function fetchTravFrame() {
  if (travInFlight) return;
  travInFlight = true;
  try {
    const res = await fetch('/api/v1/traversability.png?t=' + Date.now(), {cache: 'no-store'});
    if (res.status === 204 || !res.ok) { travOverlay = null; draw(); return; }
    const meta = JSON.parse(res.headers.get('X-Trav-Meta') || 'null');
    if (!meta) return;
    const blob = await res.blob();
    const img = await createImageBitmap(blob);
    travOverlay = {img, meta};
    draw();
  } catch (_) {}
  finally { travInFlight = false; }
}

// ------------------------------------------------------------------
// Canvas coordinate transforms & drawing
// ------------------------------------------------------------------
function resizeCanvas() {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(rect.width * dpr));
  const h = Math.max(1, Math.round(rect.height * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
    draw();
  }
}
window.addEventListener('resize', resizeCanvas);

function screen(p) {
  const dpr = window.devicePixelRatio || 1;
  return {
    x: (canvas.width / 2) + (p.x - cam.x) * cam.scale * dpr,
    y: (canvas.height / 2) - (p.y - cam.y) * cam.scale * dpr,
  };
}

function world(ev) {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const sx = (ev.clientX - rect.left) * dpr;
  const sy = (ev.clientY - rect.top) * dpr;
  return {
    x: cam.x + (sx - canvas.width / 2) / (cam.scale * dpr),
    y: cam.y - (sy - canvas.height / 2) / (cam.scale * dpr),
  };
}

function fit() {
  if (!viewMap || !baseLayer) return;
  const dpr = window.devicePixelRatio || 1;
  const [ox, oy] = viewMap.origin;
  const mw = baseLayer.width * viewMap.resolution;
  const mh = baseLayer.height * viewMap.resolution;
  cam.x = ox + mw / 2;
  cam.y = oy + mh / 2;
  const sx = (canvas.width * 0.88) / (mw * dpr);
  const sy = (canvas.height * 0.88) / (mh * dpr);
  cam.scale = Math.max(4, Math.min(200, Math.min(sx, sy)));
  draw();
}

function drawArrow(p, color, label, dashed = false) {
  const s = screen(p);
  const dpr = window.devicePixelRatio || 1;
  const len = 20 * dpr;
  const ex = s.x + Math.cos(p.yaw) * len;
  const ey = s.y - Math.sin(p.yaw) * len;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2.5 * dpr;
  if (dashed) ctx.setLineDash([5 * dpr, 4 * dpr]);
  ctx.beginPath();
  ctx.arc(s.x, s.y, 5 * dpr, 0, Math.PI * 2);
  ctx.fill();
  ctx.beginPath();
  ctx.moveTo(s.x, s.y);
  ctx.lineTo(ex, ey);
  ctx.stroke();
  const ang = Math.atan2(ey - s.y, ex - s.x);
  ctx.beginPath();
  ctx.moveTo(ex, ey);
  ctx.lineTo(ex - 8 * dpr * Math.cos(ang - 0.5), ey - 8 * dpr * Math.sin(ang - 0.5));
  ctx.lineTo(ex - 8 * dpr * Math.cos(ang + 0.5), ey - 8 * dpr * Math.sin(ang + 0.5));
  ctx.closePath();
  ctx.fill();
  if (label) {
    ctx.font = `${12 * dpr}px system-ui, sans-serif`;
    ctx.fillText(label, s.x + 8 * dpr, s.y - 8 * dpr);
  }
  ctx.restore();
}

function draw() {
  const dpr = window.devicePixelRatio || 1;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!viewMap || !baseLayer) return;

  const [ox, oy, oyaw] = viewMap.origin;
  const res = viewMap.resolution;
  const o = screen({x: ox, y: oy});
  const wpx = baseLayer.width * res * cam.scale * dpr;
  const hpx = baseLayer.height * res * cam.scale * dpr;

  // Base architectural overview PNG (or live_preview.png during mapping)
  ctx.save();
  ctx.translate(o.x, o.y);
  ctx.rotate(-(oyaw || 0));
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(baseLayer.img || baseLayer.canvas, 0, -hpx, wpx, hpx);

  // Optional translucent nav_grid.pgm overlay
  if (!viewMap.live && $('layer-nav-grid')?.checked && navGridLayer) {
    ctx.globalAlpha = 0.42;
    ctx.drawImage(navGridLayer.canvas, 0, -hpx, wpx, hpx);
  }
  ctx.restore();

  // 2.5D traversability overlay
  if ($('layer-trav').checked && travOverlay) {
    const m = travOverlay.meta;
    const to = screen({x: m.ox, y: m.oy});
    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(
      travOverlay.img,
      to.x,
      to.y - m.h * m.res * cam.scale * dpr,
      m.w * m.res * cam.scale * dpr,
      m.h * m.res * cam.scale * dpr,
    );
    ctx.restore();
  }

  // Smoothed field Nav2 path
  const fieldPath = state.field?.path || [];
  if ($('layer-field').checked && fieldPath.length >= 2) {
    ctx.save();
    ctx.strokeStyle = '#c58cff';
    ctx.lineWidth = 3 * dpr;
    ctx.beginPath();
    fieldPath.forEach(([x, y], idx) => {
      const s = screen({x, y});
      if (idx === 0) ctx.moveTo(s.x, s.y);
      else ctx.lineTo(s.x, s.y);
    });
    ctx.stroke();
    ctx.restore();
  }

  // Annotations
  const items = viewMap.annotations || [];
  if ($('layer-places').checked && !viewMap.live) {
    items.forEach((item, idx) => {
      const isSel = idx === selected;
      ctx.save();
      ctx.strokeStyle = isSel ? '#ffd166' : '#56cfe1';
      ctx.fillStyle = isSel ? 'rgba(255,209,102,0.22)' : 'rgba(86,207,225,0.14)';
      ctx.lineWidth = (isSel ? 2.5 : 1.5) * dpr;
      const verts = item.vertices || [];
      if (item.type === 'polygon' && verts.length >= 3) {
        ctx.beginPath();
        verts.forEach((v, vi) => {
          const s = screen({x: v[0], y: v[1]});
          if (vi === 0) ctx.moveTo(s.x, s.y);
          else ctx.lineTo(s.x, s.y);
        });
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
      verts.forEach(v => {
        const s = screen({x: v[0], y: v[1]});
        ctx.beginPath();
        ctx.arc(s.x, s.y, (isSel ? 5 : 3.5) * dpr, 0, Math.PI * 2);
        ctx.fillStyle = isSel ? '#ffd166' : '#56cfe1';
        ctx.fill();
      });
      if (verts.length) {
        const cx = verts.reduce((a, v) => a + v[0], 0) / verts.length;
        const cy = verts.reduce((a, v) => a + v[1], 0) / verts.length;
        const cs = screen({x: cx, y: cy});
        ctx.font = `600 ${12 * dpr}px system-ui, sans-serif`;
        ctx.fillStyle = isSel ? '#ffe29a' : '#e2edf1';
        ctx.fillText(item.name || '', cs.x + 7 * dpr, cs.y - 6 * dpr);
      }
      if ($('layer-approach').checked && item.approach_pose) {
        drawArrow(item.approach_pose, isSel ? '#ffd166' : '#78e0c6', '');
      }
      ctx.restore();
    });
  }

  // Draft polygon
  if (draft.length) {
    ctx.save();
    ctx.strokeStyle = '#ffd166';
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath();
    draft.forEach((v, i) => {
      const s = screen({x: v[0], y: v[1]});
      if (i === 0) ctx.moveTo(s.x, s.y);
      else ctx.lineTo(s.x, s.y);
    });
    ctx.stroke();
    draft.forEach(v => {
      const s = screen({x: v[0], y: v[1]});
      ctx.beginPath();
      ctx.arc(s.x, s.y, 4 * dpr, 0, Math.PI * 2);
      ctx.fillStyle = '#ffd166';
      ctx.fill();
    });
    ctx.restore();
  }

  // Robot pose (BTC Stage B / live mapping)
  if ($('layer-pose').checked) {
    if (state.current_pose) drawArrow(state.current_pose, '#78e0c6', '机器狗');
    else if (state.pose) drawArrow(state.pose, '#78e0c6', 'BTC');
  }

  // Interactive approach arrow gesture
  if (arrow) {
    drawArrow(arrow, '#ff9f1c', '停靠方向');
  }
}

// ------------------------------------------------------------------
// Map loading (v2 overview.png + raster.pgm + live-map.png)
// ------------------------------------------------------------------
function selectedMapMeta() {
  const id = $('maps').value;
  return maps.find(m => m.id === id) || null;
}

async function refreshMaps() {
  if (mapsInFlight) return;
  mapsInFlight = true;
  try {
    const data = await api('/maps');
    maps = data.maps || [];
    const sig = maps.map(m => `${m.id}:${m.map_version}:${m.session_count}:${m.can_continue_mapping}`).join('|');
    if (sig === lastSeenMapSig) return;
    lastSeenMapSig = sig;
    const sel = $('maps');
    const prev = sel.value;
    sel.innerHTML = '<option value="">选择地图</option>' +
      maps.map(m => `<option value="${escapeHtml(m.id)}">${escapeHtml(m.name)} (s${m.session_count || 1} · ${escapeHtml(m.id)})</option>`).join('');
    if (prev && maps.some(m => m.id === prev)) sel.value = prev;
    else if (state.map_id && maps.some(m => m.id === state.map_id)) sel.value = state.map_id;
    refresh();
  } catch (_) {
  } finally {
    mapsInFlight = false;
  }
}

async function showMap(id, expectedVersion = null) {
  const key = `${id}:${expectedVersion || ''}`;
  if (!id || loadingMapKey === key) return;
  loadingMapKey = key;
  try {
    const view = await api('/maps/' + encodeURIComponent(id));
    const q = '?v=' + encodeURIComponent(`${view.map_version || view.version}:${view.revision}`);
    const [overviewImg, navPgm] = await Promise.all([
      readImage(view.image + q),
      readPGM(view.nav_grid_image + q).catch(() => null),
    ]);
    viewMap = {...view, live: false};
    baseLayer = overviewImg;
    navGridLayer = navPgm;
    liveSeq = null;
    dirty = false;
    selected = -1;
    draft = [];
    $('empty').hidden = true;
    $('maps').value = id;
    rebuildPlaces();
    resizeCanvas();
    fit();
    refresh();
  } catch (err) {
    say(`加载地图画布失败：${err.message}`);
  } finally {
    loadingMapKey = null;
  }
}

async function showLiveMappingPreview(meta) {
  const now = performance.now();
  const seq = meta?.seq ?? null;
  if (liveMapInFlight) return;
  if (seq !== null && seq === liveSeq && (now - lastLiveFetchAt) < 2000) return;
  if (seq === null && (now - lastLiveFetchAt) < 2000) return;
  liveMapInFlight = true;
  lastLiveFetchAt = now;
  try {
    const url = seq !== null ? `/api/v1/live-map.png?seq=${encodeURIComponent(seq)}` : `/api/v1/live-map.png?t=${Date.now()}`;
    const res = await fetch(url, {cache: 'no-store'});
    if (!res.ok) return;
    const hdrMeta = JSON.parse(res.headers.get('X-Live-Map-Meta') || 'null') || meta;
    if (!hdrMeta || !hdrMeta.origin || !hdrMeta.resolution) return;
    const blob = await res.blob();
    const img = await createImageBitmap(blob);
    liveSeq = hdrMeta.seq ?? seq;
    const first = !viewMap || !viewMap.live;
    viewMap = {
      id: state.map_id,
      name: state.mapping_mode === 'continue' ? '二次建图实时预览' : '实时建图预览',
      version: state.map_version,
      revision: '',
      resolution: hdrMeta.resolution,
      origin: hdrMeta.origin,
      annotations: [],
      live: true,
    };
    baseLayer = {img, width: img.width, height: img.height};
    navGridLayer = null;
    $('empty').hidden = true;
    resizeCanvas();
    if (first) fit();
    else draw();
  } catch (_) {
  } finally {
    liveMapInFlight = false;
  }
}

// ------------------------------------------------------------------
// BTC Status Formatting & UI Refresh
// ------------------------------------------------------------------
function computeBtcDisplay() {
  const phase = state.phase;
  const loc = state.localization;
  const mStatus = state.mapping_status;
  const stage = state.stage || loc?.stage || mStatus?.phase || null;

  if (phase === 'continue_waiting_lock' || stage === 'continue_waiting_lock') {
    const travel = Number(state.travel_m ?? mStatus?.travel_m ?? 0).toFixed(1);
    const hits = Number(state.double_lock_hits ?? mStatus?.double_lock_hits ?? 0);
    return {
      pill: `双锁定位中 ${hits}/2`,
      cls: 'warn',
      line: `冷启动双锁定位中（请移动 ≥ 2 m）：已走 ${travel} m，命中 ${hits}/2`,
      metrics: mStatus?.message || '等待与旧地图建立跨日/跨次双锁连接…',
    };
  }
  if (phase === 'mapping' || phase === 'mapping_starting' || phase === 'finalizing') {
    const kfs = mStatus?.kfs ?? 0;
    const btcKfs = mStatus?.btc_kfs ?? 0;
    const loops = mStatus?.loops ?? 0;
    const travel = Number(mStatus?.travel_m ?? 0).toFixed(1);
    const segNote = mStatus?.segformer_ok === false ? ' · SegFormer 未就绪' : '';
    return {
      pill: phase === 'finalizing' ? 'GNC-LM 封版中' : `建图中 KF=${kfs}`,
      cls: 'warn',
      line: phase === 'finalizing'
        ? '正在运行 Batch GNC-LM 与双地图封版导出…'
        : `建图中：KF ${kfs}，BTC-KF ${btcKfs}，回环 ${loops}，里程 ${travel} m${segNote}`,
      metrics: mStatus?.message || '',
    };
  }
  if (phase === 'ready' && state.mode === 'localization') {
    if (stage === 'STAGE_B_TRACKING' || loc?.navigation_state === 'OK') {
      const ov = state.ov30 != null ? Math.round(Number(state.ov30) * 100) : (loc?.ov30 != null ? Math.round(Number(loc.ov30) * 100) : 0);
      const rmseCm = state.rmse != null ? (Number(state.rmse) * 100).toFixed(1) : (loc?.rmse != null ? (Number(loc.rmse) * 100).toFixed(1) : '0.0');
      const tiles = state.active_tiles ?? loc?.active_tiles ?? 0;
      const lam = state.deg_lambda_min != null ? Number(state.deg_lambda_min).toFixed(0) : '—';
      return {
        pill: `BTC Stage B · ${ov}%`,
        cls: 'ok',
        line: `BTC 已锁定（Stage B）：ov30=${ov}%，RMSE=${rmseCm} cm，活跃瓦片 ${tiles}`,
        metrics: `H_tt λ_min=${lam}${loc?.s2_ms != null ? ` · S2 ${Number(loc.s2_ms).toFixed(1)} ms` : ''}`,
      };
    }
    if (stage === 'DEGRADED' || loc?.navigation_state === 'DEGRADED') {
      return {
        pill: 'BTC 定位降级',
        cls: 'warn',
        line: '定位降级，正在自动重锁',
        metrics: `ov30=${state.ov30 != null ? Math.round(Number(state.ov30) * 100) + '%' : '—'} · 命中 ${Number(state.double_lock_hits ?? 0)}/2`,
      };
    }
    const travel = Number(state.travel_m ?? loc?.travel_m ?? 0).toFixed(1);
    const hits = Number(state.double_lock_hits ?? loc?.double_lock_hits ?? 0);
    return {
      pill: `BTC Stage A ${hits}/2`,
      cls: 'warn',
      line: `冷启动双锁定位中（请移动 ≥ 2 m）：已走 ${travel} m，命中 ${hits}/2`,
      metrics: `活跃瓦片 ${state.active_tiles ?? loc?.active_tiles ?? 0}${loc?.btc_ms != null ? ` · BTC ${Number(loc.btc_ms).toFixed(1)} ms` : ''}`,
    };
  }
  if (phase === 'error') {
    return {
      pill: 'BTC 异常',
      cls: 'bad',
      line: `会话异常：${state.message || '进程已退出'}`,
      metrics: '请点击「停止并重置会话」或重新「加载地图」。',
    };
  }
  return {
    pill: 'BTC 待机',
    cls: '',
    line: '请选择一张 v2 地图并点击「加载地图」，或开始建图。',
    metrics: '',
  };
}

function pillHtml(label, cls) {
  return `<span class="pill pill-${cls}">${label}</span>`;
}

function renderSensorPills(diag) {
  if (!diag) { $('sensor-pills').innerHTML = ''; return; }
  const out = [];
  out.push(pillHtml(`网口 ${diag.ethernet.up ? 'UP' : 'DOWN'}`, diag.ethernet.up ? 'ok' : 'bad'));
  out.push(pillHtml(diag.time_sync.ready ? 'PTP OK' : 'PTP 未锁', diag.time_sync.ready ? 'ok' : 'warn'));
  const sClass = st => st === 'ok' ? 'ok' : (st === 'waiting' || st === 'restarting') ? 'warn' : 'bad';
  const sText = (name, obj) => {
    if (obj.status === 'ok') return `${name} ${obj.hz ?? '?'}Hz`;
    if (obj.status === 'restarting') return `${name} 重连中`;
    if (obj.status === 'exited') return `${name} 退出`;
    if (obj.status === 'stale') return `${name} 断流`;
    return `${name} 等待`;
  };
  out.push(pillHtml(sText('RGB-D', diag.camera), sClass(diag.camera.status)));
  out.push(pillHtml(sText('LiDAR', diag.lidar), sClass(diag.lidar.status)));
  out.push(pillHtml(sText('IMU', diag.imu), sClass(diag.imu.status)));
  $('sensor-pills').innerHTML = out.join('');
}

function refresh() {
  $('connection').textContent = online ? '在线' : '断开';
  $('connection').className = 'badge ' + (online ? 'badge-ok' : 'badge-bad');

  const navEnabled = !!state.nav_enabled;
  const mappingActive = !!state.mapping_active;
  const ready = state.phase === 'ready';

  // BTC status pill & card
  const btc = computeBtcDisplay();
  const btcPill = $('btc-pill');
  btcPill.textContent = btc.pill;
  btcPill.className = 'badge' + (btc.cls ? ` badge-${btc.cls}` : '');
  const btcCard = $('btc-card');
  btcCard.className = 'btc-card' + (btc.cls ? ` btc-${btc.cls}` : '');
  $('btc-status-text').textContent = btc.line;
  $('btc-metrics').textContent = btc.metrics;

  // Control mode badge
  const modeBadge = $('control-mode');
  if (mappingActive) {
    modeBadge.textContent = state.phase === 'continue_waiting_lock' ? '二次建图待锁' : '建图中';
    modeBadge.className = 'badge badge-warn';
  } else if (navEnabled) {
    modeBadge.textContent = state.field?.armed ? '导航已授权' : '导航已开启';
    modeBadge.className = 'badge badge-ok';
  } else {
    modeBadge.textContent = '待命（未授权运动）';
    modeBadge.className = 'badge';
  }

  // /map badge
  const mapBadge = $('map-ready-badge');
  if (mappingActive) {
    mapBadge.textContent = '实时双地图预览';
    mapBadge.className = 'badge badge-warn';
  } else if (state.map_ready && state.static_map) {
    mapBadge.textContent = `/map ${state.static_map.width}×${state.static_map.height} (${state.static_map.resolution}m)`;
    mapBadge.className = 'badge badge-ok';
  } else if (state.phase === 'loading') {
    mapBadge.textContent = '校验 /map…';
    mapBadge.className = 'badge badge-warn';
  } else {
    mapBadge.textContent = '未加载地图';
    mapBadge.className = 'badge';
  }

  // Top status lines
  const phaseLabel = PHASE_TEXT[state.phase] || state.phase;
  $('activity').textContent = `会话：${phaseLabel}${state.map_id ? ` (${state.map_id})` : ''}${state.message ? ' · ' + state.message : ''}`;

  const pose = state.current_pose || state.pose;
  $('pose-status').textContent = pose
    ? `${btc.line} · (${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}, ${(pose.yaw * 180 / Math.PI).toFixed(0)}°)`
    : `BTC 定位：${btc.line}`;

  const ns = state.nav_startup || {};
  const baseStr = state.field?.base_connected ? (state.field.base_ready ? (state.field.armed ? '底盘已授权' : '底盘就绪(待命)') : '底盘未站立') : '底盘未连';
  $('nav-detail').textContent = ready
    ? `导航栈：${NAV_STARTUP_TEXT[ns.phase] || ns.phase || '—'} · ${baseStr}`
    : '导航栈：未加载';

  $('inputs').textContent = `传感器：${state.inputs?.message || '—'}`;
  renderSensorPills(state.inputs?.diagnostics);

  // Sensor reconnect buttons — ALWAYS clickable in live mode!
  const canReconnect = online && state.inputs?.can_restart !== false && state.inputs?.phase !== 'off' && state.inputs?.phase !== 'external';
  $('reconnect-group').hidden = !canReconnect;
  $('reconnect-camera').disabled = !canReconnect;
  $('reconnect-lidar').disabled = !canReconnect;
  $('reconnect-all').disabled = !canReconnect;

  // Map load & continue-mapping buttons
  const selMeta = selectedMapMeta();
  $('load').disabled = !online || !selMeta || mappingActive || state.phase === 'loading';
  const contBtn = $('continue-mapping');
  const showContinue = !!(selMeta && selMeta.can_continue_mapping);
  contBtn.hidden = !showContinue;
  contBtn.disabled = !online || !showContinue || mappingActive || !state.models_unloaded || state.phase === 'loading';
  contBtn.title = !state.models_unloaded
    ? '请先点击「卸载模型」释放显存后再继续建图'
    : '基于所选 v2 地图继续建图并在封版后原地升级';

  // Core buttons
  $('nav-start').disabled = !online || !ready || navEnabled || !state.map_ready;
  $('nav-stop').disabled = !online;
  if (state.phase === 'error' || state.phase === 'loading' || state.phase === 'continue_waiting_lock') {
    $('nav-stop').textContent = '停止并重置会话';
  } else {
    $('nav-stop').textContent = '停止导航（接管）';
  }

  const qPhase = state.model?.phase || 'idle';
  const vPhase = state.voice_models?.phase || 'unloaded';
  const qMap = {ready: 'Qwen 就绪', loading: 'Qwen 加载中…', checking: 'Qwen 检查中…', stopping: 'Qwen 卸载中…', idle: 'Qwen 未加载', error: 'Qwen 错误'};
  const vMap = {ready: '语音就绪', loading: '语音加载中…', unloaded: '语音未加载', error: '语音错误'};
  $('models-summary').textContent = `${qMap[qPhase] || qPhase} · ${vMap[vPhase] || vPhase}`;

  const bothLoaded = qPhase === 'ready' && vPhase === 'ready';
  const bothLoading = (qPhase === 'loading' || qPhase === 'checking') && vPhase === 'loading';
  $('models-load').disabled = !online || mappingActive || bothLoaded || bothLoading || qPhase === 'stopping';
  $('models-unload').disabled = !online || (state.models_unloaded && qPhase === 'idle' && vPhase === 'unloaded') || qPhase === 'stopping';

  $('mapping').disabled = !online || mappingActive || !state.models_unloaded || state.phase === 'loading';
  $('mapping').title = state.models_unloaded ? '' : '请先点击「卸载模型」释放显存后再开始建图';
  $('finish').disabled = !online || state.phase !== 'mapping';
  $('finish').title = state.phase === 'continue_waiting_lock' ? '等待 BTC 双锁定位完成后才可封版' : '';

  const rec = state.field_recording;
  $('field-recording').textContent = rec
    ? (rec.status === 'recording' ? `录制中：${rec.bag}` : rec.status === 'saved' ? `已保存：${rec.bag}` : `录制失败：${rec.message || ''}`)
    : '';

  // BTC re-localization & speed controls
  $('clear').disabled = !online || !ready;

  const sp = state.field?.speed;
  if (sp && sp.forward_m_s != null && !speedSynced) {
    $('field-speed').value = sp.forward_m_s.toFixed(1);
    speedSynced = true;
  }
  $('field-speed-apply').disabled = !online || !ready || !state.field?.stack_ready;
  $('field-speed-status').textContent = sp && sp.forward_m_s != null
    ? `当前速度上限：${sp.forward_m_s} m/s（${sp.gear_label || ''}）`
    : (ready ? '等待 Nav2 控制器激活后可调速' : '');

  // Chat & pause/resume
  const chatBusy = agentSending || !!state.field?.pending;
  $('field-send').disabled = !online || qPhase !== 'ready' || chatBusy;
  $('field-send').textContent = chatBusy ? '处理中…' : '发送给小浙';
  $('field-pause').disabled = !online || !ready || !navEnabled;
  $('field-resume').disabled = !online || !ready || !navEnabled;

  // Render field events
  const evList = $('field-events');
  const events = (state.field?.events || []).slice(-20);
  evList.innerHTML = events.map(e => `<li>[${escapeHtml(e.kind)}] ${escapeHtml(e.text || '')}</li>`).join('');

  // Annotation toolbar
  $('map-toolbar').hidden = activeTab !== 'edit' || !viewMap || !!viewMap.live;
  const canEdit = !!viewMap && !viewMap.live && !navEnabled;
  for (const id of ['point', 'mark-robot', 'polygon', 'edit', 'approach', 'remove-approach', 'rename', 'delete', 'save', 'reload',
                     'tb-edit', 'tb-point', 'tb-polygon', 'tb-robot-point', 'tb-save']) {
    if ($(id)) $(id).disabled = !canEdit;
  }
  if ($('save')) $('save').textContent = dirty ? '保存标注 *' : '保存标注';
  if ($('tb-save')) $('tb-save').textContent = dirty ? '保存标注 *' : '保存标注';
  if ($('revision')) $('revision').textContent = viewMap?.revision ? `#${viewMap.revision.slice(0, 6)}` : '';
  if ($('tb-undo')) $('tb-undo').hidden = tool !== 'polygon' || draft.length === 0;
  if ($('tb-finish-poly')) $('tb-finish-poly').hidden = tool !== 'polygon' || draft.length < 3;

  updateCamPreview();
  updateTravOverlay();
  window.navigationVoice?.refresh?.();
  draw();
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
}

// ------------------------------------------------------------------
// Polling loop (decoupled from map list & raster downloads; never blocks /state!)
// ------------------------------------------------------------------
async function poll() {
  if (pollInFlight) return;
  pollInFlight = true;
  try {
    const next = await api('/state');
    online = true;
    lastStateAt = performance.now();
    const prevPhase = state.phase;
    state = next;
    if (prevPhase !== state.phase && state.phase !== 'ready') speedSynced = false;
    refresh();

    refreshMaps();
    if (state.phase === 'mapping' || state.phase === 'continue_waiting_lock') {
      const liveMeta = state.live_map_meta || state.mapping_grid;
      if (liveMeta) {
        showLiveMappingPreview(liveMeta);
      } else if (state.phase === 'continue_waiting_lock' && state.map_id && (!viewMap || viewMap.id !== state.map_id)) {
        showMap(state.map_id);
      }
    } else if (state.map_id && state.mode === 'localization' && state.phase !== 'mapping') {
      if (!viewMap || viewMap.live || viewMap.id !== state.map_id || (state.map_version && viewMap.version !== state.map_version)) {
        showMap(state.map_id, state.map_version);
      }
    }
  } catch (_) {
    online = false;
    refresh();
  } finally {
    pollInFlight = false;
  }
}

function action(fn) {
  return async (...args) => {
    try { await fn(...args); }
    catch (err) { say(`操作失败：${err.message}`); }
    finally { poll(); }
  };
}

// ------------------------------------------------------------------
// Core Button Handlers
// ------------------------------------------------------------------
$('load').onclick = action(async () => {
  const id = $('maps').value;
  if (!id) throw new Error('请先选择一张地图');
  say(`正在加载地图 ${id} 并校验 /map…`);
  await api('/session/load', 'POST', {map_id: id});
  if (!viewMap || viewMap.id !== id) await showMap(id);
});

$('continue-mapping').onclick = action(async () => {
  const id = $('maps').value;
  if (!id) throw new Error('请先选择一张支持二次建图的地图');
  say(`正在基于地图 ${id} 启动继续建图…`);
  await api('/session/continue_mapping', 'POST', {map_id: id});
});

$('maps').onchange = () => refresh();
$('fit').onclick = fit;

$('nav-start').onclick = action(async () => {
  say('正在开启导航…');
  const res = await api('/navigation/start', 'POST', {});
  say(res.message || '导航已开启');
});

$('nav-stop').onclick = action(async () => {
  window.navigationVoice?.interrupt?.();
  if (agentActive) {
    agentActive.abort();
    agentActive = null;
  }
  say('正在停止导航并解除底盘控制（接管）…');
  const res = await api('/navigation/stop', 'POST', {});
  say(res.message || '已停止导航并解除底盘控制');
});

$('models-load').onclick = action(async () => {
  say('正在同时加载语音模型（ASR/TTS）和 Qwen…');
  const res = await api('/models/load', 'POST', {});
  say(res.message || '已开始加载模型');
});

$('models-unload').onclick = action(async () => {
  say('正在卸载语音模型与 Qwen…');
  const res = await api('/models/unload', 'POST', {});
  say(res.message || '已卸载模型');
});

$('mapping').onclick = action(async () => {
  const name = $('map-name').value.trim();
  if (!name) throw new Error('请先输入新地图名称');
  say(`正在启动建图：${name}…`);
  await api('/session/mapping', 'POST', {name});
});

$('finish').onclick = action(async () => {
  say('正在运行 GNC-LM 封版保存地图…');
  await api('/session/finish', 'POST', {});
});

// Independent sensor reconnect buttons
for (const [id, target, label] of [
  ['reconnect-camera', 'camera', 'RGB-D 相机'],
  ['reconnect-lidar', 'lidar', 'LiDAR'],
  ['reconnect-all', 'all', '全部传感器'],
]) {
  $(id).onclick = action(async () => {
    say(`正在重连 ${label}…`);
    const res = await api('/inputs/restart', 'POST', {target});
    say(res.message || `已触发重连 ${label}`);
  });
}

// BTC re-localization & speed
$('clear').onclick = action(async () => {
  const res = await api('/localization/clear', 'POST', {});
  say(res.message || '已触发 BTC 重新定位，请移动机器狗 ≥ 2 m。');
});

$('field-speed-apply').onclick = action(async () => {
  const val = Number($('field-speed').value);
  const res = await api('/field/speed', 'POST', {forward_m_s: val});
  say(res.message || '速度已更新');
});

$('field-pause').onclick = action(async () => {
  const res = await api('/field/pause', 'POST', {});
  say(res.message || '已暂停导航');
});

$('field-resume').onclick = action(async () => {
  const res = await api('/field/resume', 'POST', {});
  say(res.message || '已恢复导航');
});

// Chat with 小浙
async function sendChatMessage() {
  if (agentSending || state.field?.pending) return;
  const promptEl = $('field-prompt');
  const text = promptEl.value.trim();
  if (!text) return;
  agentSending = true;
  refresh();
  $('field-result').textContent = '小浙思考中…';
  let cleared = false;
  const clearOnce = () => {
    if (!cleared) {
      if (promptEl.value.trim() === text) promptEl.value = '';
      cleared = true;
    }
  };
  try {
    const {order} = await api('/agent/order', 'POST', {});
    if (window.navigationVoice?.sendTyped?.(text, order)) {
      clearOnce();
      return;
    }
    if (agentActive) agentActive.abort();
    const ctrl = new AbortController();
    agentActive = ctrl;
    const res = await fetch('/api/v1/agent/chat', {
      method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-Console-Client': clientId},
      signal: ctrl.signal,
      body: JSON.stringify({
        text, order, source: 'text',
        session_id: state.session_id || null,
        map_version: state.map_version || null,
      }),
    });
    if (!res.ok) {
      const err = await res.json().catch(() => ({}));
      throw new Error(err.message || `HTTP ${res.status}`);
    }
    const reader = res.body.getReader();
    const dec = new TextDecoder();
    let buf = '';
    while (true) {
      const {done, value} = await reader.read();
      if (done) break;
      buf += dec.decode(value, {stream: true});
      let idx;
      while ((idx = buf.indexOf('\n')) >= 0) {
        const line = buf.slice(0, idx).trim();
        buf = buf.slice(idx + 1);
        if (!line) continue;
        const frame = JSON.parse(line);
        if (frame.type === 'accepted') {
          clearOnce();
        } else if (frame.type === 'progress' || frame.type === 'final') {
          clearOnce();
          $('field-result').textContent = frame.text || '';
        } else if (frame.type === 'error') {
          $('field-result').textContent = `错误：${frame.message}`;
        }
      }
    }
  } catch (err) {
    if (err.name !== 'AbortError') $('field-result').textContent = `发送失败：${err.message}`;
  } finally {
    agentActive = null;
    agentSending = false;
    refresh();
    poll();
  }
}

$('field-send').onclick = sendChatMessage;
$('field-prompt').onkeydown = ev => {
  if (ev.key === 'Enter' && !ev.shiftKey) { ev.preventDefault(); sendChatMessage(); }
};

// ------------------------------------------------------------------
// Annotation tools & Quick Popover
// ------------------------------------------------------------------
function setTool(next) {
  tool = next;
  arrow = null;
  $('gesture').hidden = true;
  if (next !== 'polygon') draft = [];
  canvas.className = (next === 'point' || next === 'polygon' || next === 'approach')
    ? 'cursor-crosshair' : 'cursor-grab';
  for (const [id, t] of [['tb-edit', 'edit'], ['tb-point', 'point'], ['tb-polygon', 'polygon'],
                         ['edit', 'edit'], ['point', 'point'], ['polygon', 'polygon'], ['approach', 'approach']]) {
    if ($(id)) $(id).classList.toggle('active', tool === t);
  }
  refresh();
}

function rebuildPlaces() {
  const list = $('place-list');
  const items = viewMap?.annotations || [];
  if (!items.length) {
    list.innerHTML = '<div class="place-empty">暂无地点标注</div>';
    $('place-name').value = '';
    return;
  }
  list.innerHTML = items.map((it, i) => `
    <div class="place-item ${i === selected ? 'selected' : ''}" data-idx="${i}">
      <span class="place-tag">${it.type === 'polygon' ? '区' : '点'}</span>
      <span class="place-item-name">${escapeHtml(it.name || '')}</span>
      <span class="place-tag">${it.approach_pose ? '停靠✓' : '无停靠'}</span>
    </div>`).join('');
  list.querySelectorAll('.place-item').forEach(el => {
    el.onclick = () => {
      selected = Number(el.dataset.idx);
      $('place-name').value = items[selected]?.name || '';
      rebuildPlaces();
      draw();
    };
  });
  if (selected >= 0 && items[selected]) $('place-name').value = items[selected].name || '';
}

function openPopover({kind, vertices, robotPose = null}) {
  popoverCtx = {kind, vertices, robotPose};
  $('pop-title').textContent = kind === 'polygon' ? '命名区域' : (robotPose ? '标记当前狗位置' : '快速标点');
  $('pop-name').value = '';
  const px = robotPose ? robotPose.x : vertices[0][0];
  const py = robotPose ? robotPose.y : vertices[0][1];
  const free = isFreeWorld(px, py);
  $('pop-approach').checked = free !== false;
  $('pop-free-hint').textContent = free === true ? '该位置在可通行格，可直接设为停靠点。'
    : free === false ? '该位置非可通行格，取消勾选停靠点或调整位置。' : '';
  $('pop-free-hint').className = 'hint ' + (free === true ? 'cell-ok' : free === false ? 'cell-bad' : '');
  $('place-popover').hidden = false;
  $('pop-name').focus();
}

function closePopover() {
  popoverCtx = null;
  $('place-popover').hidden = true;
}

function commitPopover() {
  if (!popoverCtx || !viewMap) return;
  const name = $('pop-name').value.trim();
  if (!name) { say('请输入地点名称'); return; }
  const {kind, vertices, robotPose} = popoverCtx;
  const entry = {name, type: kind, vertices};
  if ($('pop-approach').checked) {
    entry.approach_pose = robotPose
      ? {x: robotPose.x, y: robotPose.y, yaw: robotPose.yaw}
      : {x: vertices[0][0], y: vertices[0][1], yaw: 0.0};
  }
  viewMap.annotations.push(entry);
  selected = viewMap.annotations.length - 1;
  dirty = true;
  draft = [];
  closePopover();
  rebuildPlaces();
  refresh();
}

$('pop-ok').onclick = commitPopover;
$('pop-cancel').onclick = closePopover;
$('pop-name').onkeydown = ev => {
  if (ev.key === 'Enter') { ev.preventDefault(); commitPopover(); }
  else if (ev.key === 'Escape') closePopover();
};

function markRobotPose() {
  const p = state.current_pose || state.pose;
  if (!p) { say('当前没有可用机器人位姿'); return; }
  openPopover({kind: 'point', vertices: [[p.x, p.y, 0]], robotPose: p});
}

async function saveAnnotations() {
  if (!viewMap || viewMap.live) return;
  const saved = await api(`/maps/${encodeURIComponent(viewMap.id)}/annotations`, 'PUT', {
    version: viewMap.version,
    revision: viewMap.revision,
    annotations: viewMap.annotations,
  });
  viewMap = {...saved, live: false};
  dirty = false;
  rebuildPlaces();
  say('标注已保存（已自动绑定 anchor_kf_id）并同步到当前地图地点库。');
  refresh();
}

$('point').onclick = $('tb-point').onclick = () => setTool('point');
$('polygon').onclick = $('tb-polygon').onclick = () => setTool('polygon');
$('edit').onclick = $('tb-edit').onclick = () => setTool('edit');
$('mark-robot').onclick = $('tb-robot-point').onclick = markRobotPose;
$('approach').onclick = () => {
  if (selected < 0) { say('请先在地点列表中选择一个地点'); return; }
  setTool('approach');
  say('在地图可通行区域按住拖动，设定停靠位置与朝向。');
};
$('remove-approach').onclick = () => {
  if (selected < 0 || !viewMap) return;
  delete viewMap.annotations[selected].approach_pose;
  dirty = true;
  rebuildPlaces();
  refresh();
};
$('rename').onclick = () => {
  if (selected < 0 || !viewMap) return;
  const n = $('place-name').value.trim();
  if (!n) return;
  viewMap.annotations[selected].name = n;
  dirty = true;
  rebuildPlaces();
  refresh();
};
$('delete').onclick = () => {
  if (selected < 0 || !viewMap) return;
  viewMap.annotations.splice(selected, 1);
  selected = -1;
  dirty = true;
  rebuildPlaces();
  refresh();
};
$('place-finish').onclick = $('tb-finish-poly').onclick = () => {
  if (draft.length >= 3) openPopover({kind: 'polygon', vertices: draft.slice()});
};
$('tb-undo').onclick = () => { draft.pop(); refresh(); };
$('place-cancel').onclick = () => { draft = []; setTool('pan'); };
$('save').onclick = $('tb-save').onclick = action(saveAnnotations);
$('reload').onclick = action(async () => { if (viewMap && !viewMap.live) await showMap(viewMap.id); });

$('gesture-confirm').onclick = action(async () => {
  if (!arrow) return;
  const a = arrow;
  arrow = null;
  $('gesture').hidden = true;
  if (tool === 'approach' && selected >= 0 && viewMap) {
    viewMap.annotations[selected].approach_pose = a;
    dirty = true;
    rebuildPlaces();
  }
  setTool('pan');
});
$('gesture-cancel').onclick = () => { arrow = null; $('gesture').hidden = true; setTool('pan'); };

// Canvas pointer events
canvas.onwheel = ev => {
  ev.preventDefault();
  if (!viewMap) return;
  const before = world(ev);
  const factor = ev.deltaY < 0 ? 1.15 : 1 / 1.15;
  cam.scale = Math.max(4, Math.min(250, cam.scale * factor));
  const after = world(ev);
  cam.x += before.x - after.x;
  cam.y += before.y - after.y;
  draw();
};

canvas.onpointerdown = ev => {
  if (!viewMap || ev.button !== 0) return;
  const p = world(ev);
  if (tool === 'point') {
    openPopover({kind: 'point', vertices: [[p.x, p.y, 0]]});
    return;
  }
  if (tool === 'polygon') {
    draft.push([p.x, p.y, 0]);
    refresh();
    return;
  }
  if (tool === 'approach') {
    arrow = {x: p.x, y: p.y, yaw: 0};
    drag = {kind: 'arrow'};
    canvas.setPointerCapture(ev.pointerId);
    draw();
    return;
  }
  if (tool === 'edit') {
    const items = viewMap.annotations || [];
    const hitTol = 12 / cam.scale;
    for (let i = 0; i < items.length; i++) {
      for (let vi = 0; vi < (items[i].vertices || []).length; vi++) {
        const v = items[i].vertices[vi];
        if (Math.hypot(v[0] - p.x, v[1] - p.y) <= hitTol) {
          selected = i;
          drag = {kind: 'vertex', i, vi};
          canvas.setPointerCapture(ev.pointerId);
          rebuildPlaces();
          draw();
          return;
        }
      }
    }
  }
  drag = {kind: 'pan', x: ev.clientX, y: ev.clientY, cx: cam.x, cy: cam.y};
  canvas.setPointerCapture(ev.pointerId);
};

canvas.onpointermove = ev => {
  if (!viewMap) return;
  const p = world(ev);
  $('coordinates').textContent = `x=${p.x.toFixed(2)} m, y=${p.y.toFixed(2)} m`;
  if (!drag) return;
  if (drag.kind === 'pan') {
    cam.x = drag.cx - (ev.clientX - drag.x) / cam.scale;
    cam.y = drag.cy + (ev.clientY - drag.y) / cam.scale;
    draw();
  } else if (drag.kind === 'arrow' && arrow) {
    if (Math.hypot(p.x - arrow.x, p.y - arrow.y) > 0.05) {
      arrow.yaw = Math.atan2(p.y - arrow.y, p.x - arrow.x);
    }
    draw();
  } else if (drag.kind === 'vertex') {
    viewMap.annotations[drag.i].vertices[drag.vi][0] = p.x;
    viewMap.annotations[drag.i].vertices[drag.vi][1] = p.y;
    dirty = true;
    draw();
  }
};

canvas.onpointerup = () => {
  if (!drag) return;
  const kind = drag.kind;
  drag = null;
  if (kind === 'arrow' && arrow) {
    $('gesture-help').textContent = `停靠点 (${arrow.x.toFixed(2)}, ${arrow.y.toFixed(2)}, ${(arrow.yaw * 180 / Math.PI).toFixed(0)}°)`;
    $('gesture').hidden = false;
  }
};

canvas.ondblclick = () => {
  if (tool === 'polygon' && draft.length >= 3) {
    openPopover({kind: 'polygon', vertices: draft.slice()});
  }
};

for (const id of ['layer-nav-grid', 'layer-places', 'layer-approach', 'layer-pose', 'layer-trav', 'layer-field']) {
  $(id).onchange = () => {
    if (id === 'layer-trav') updateTravOverlay();
    draw();
  };
}

window.addEventListener('keydown', ev => {
  if (['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement?.tagName)) return;
  if ((ev.ctrlKey || ev.metaKey) && ev.key.toLowerCase() === 's' && activeTab === 'edit') {
    ev.preventDefault();
    action(saveAnnotations)();
  } else if (activeTab === 'edit' && ev.key.toLowerCase() === 'p') setTool('point');
  else if (activeTab === 'edit' && ev.key.toLowerCase() === 'g') setTool('polygon');
  else if (activeTab === 'edit' && ev.key.toLowerCase() === 'v') setTool('edit');
  else if (ev.key === 'Escape') { closePopover(); setTool('pan'); }
});

setAsideTab('control');
resizeCanvas();
poll();
setInterval(poll, 1000);
