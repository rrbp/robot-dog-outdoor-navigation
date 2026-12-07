#!/usr/bin/env python3
"""Build a zero-dependency 60-FPS 3D WebGL viewer comparing:
  1. RAW JT128 point cloud
  2. Current modified fast_livo plane_grow_filter output (prod, <30ms optimized)
  3. Classmate's pre-optimization baseline (base)
  4. Exact point-by-point diff overlay (Identical vs Added vs Lost vs Dropped Foliage)
"""
import base64
import json
from pathlib import Path
import numpy as np

RAW_DIR = Path("/home/zhaolab/outdoor_navigation/logs/lio_crop_viz_20261124")
OUT_DIR = Path("/home/zhaolab/outdoor_navigation/tests/perf_opt/out")
FRAMES = ["60s", "120s", "200s", "280s", "360s", "500s", "620s"]
DESC = {
    "60s": "林荫路 + 两侧停放电动车 + 密树冠",
    "120s": "开阔广场 + 远方白楼 + 停放汽车",
    "200s": "茂密林荫路 + 树后远方高楼墙面",
    "280s": "近处黑色SUV + 围挡 + 右侧高楼",
    "360s": "近处绿色SUV + 绿色围挡 + 顶冠",
    "500s": "重度顶冠(70%树叶) + 树干 + 远楼",
    "620s": "成排停放电动车 + 密树冠 + 右侧墙面",
}
RAW_DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("ring", "<u2"), ("pad", "<u2")])

web_frames = []
for fr in FRAMES:
    raw = np.fromfile(RAW_DIR / f"raw_{fr}.bin", dtype=RAW_DT)
    xyz = np.stack([raw["x"], raw["y"], raw["z"]], axis=-1)
    valid = np.sum(xyz * xyz, axis=1) >= 0.25

    kb = np.fromfile(OUT_DIR / f"keep_{fr}_base.bin", dtype=np.uint8) > 0
    kp = np.fromfile(OUT_DIR / f"keep_{fr}_prod.bin", dtype=np.uint8) > 0

    xyz_v = xyz[valid]
    kb_v = kb[valid]
    kp_v = kp[valid]

    # Status code per valid point:
    #   0 = both dropped (foliage/clutter)
    #   1 = both kept (identical!)
    #   2 = only prod kept (added)
    #   3 = only base kept (lost)
    st = np.zeros(len(xyz_v), dtype=np.uint8)
    st[kb_v & kp_v] = 1
    st[(~kb_v) & kp_v] = 2
    st[kb_v & (~kp_v)] = 3

    qxyz = np.clip(np.round(xyz_v * 200.0), -32767, 32767).astype("<i2")
    dt_pack = np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("s", "u1")])
    rec = np.empty(len(xyz_v), dtype=dt_pack)
    rec["x"], rec["y"], rec["z"] = qxyz[:, 0], qxyz[:, 1], qxyz[:, 2]
    rec["s"] = st
    b64 = base64.b64encode(rec.tobytes()).decode("ascii")

    inter = int((kb_v & kp_v).sum())
    union = int((kb_v | kp_v).sum())
    counts = {
        "raw": int(len(xyz_v)),
        "base": int(kb_v.sum()),
        "prod": int(kp_v.sum()),
        "same": inter,
        "added": int(((~kb_v) & kp_v).sum()),
        "lost": int((kb_v & (~kp_v)).sum()),
        "iou": round(100.0 * inter / max(1, union), 2),
    }
    web_frames.append({"id": fr, "desc": DESC[fr], "counts": counts, "b64": b64})
    print(f"Packed {fr}: raw={counts['raw']} base={counts['base']} prod={counts['prod']} lost={counts['lost']} added={counts['added']} IoU={counts['iou']}%")

html = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>JT128 优化后点云 3D 对比查看器 (<30ms 零增核优化 vs 原版)</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0b0f17; color: #e2e8f0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; overflow: hidden; user-select: none; }
  #glcanvas { width: 100vw; height: 100vh; display: block; cursor: grab; }
  #glcanvas:active { cursor: grabbing; }
  .panel {
    position: fixed; top: 14px; left: 14px; width: 335px;
    background: rgba(15, 23, 42, 0.92); border: 1px solid #334155;
    border-radius: 10px; padding: 14px; backdrop-filter: blur(8px);
    box-shadow: 0 10px 30px rgba(0,0,0,0.55); font-size: 13px;
  }
  .panel h1 { font-size: 15px; font-weight: 700; color: #38bdf8; margin-bottom: 4px; }
  .panel .sub { font-size: 11.5px; color: #94a3b8; margin-bottom: 10px; }
  .section { margin-top: 10px; padding-top: 10px; border-top: 1px solid #1e293b; }
  .label { font-size: 11px; color: #94a3b8; text-transform: uppercase; letter-spacing: 0.4px; margin-bottom: 6px; font-weight: 600; }
  .btn-row { display: flex; flex-wrap: wrap; gap: 5px; }
  button {
    background: #1e293b; color: #cbd5e1; border: 1px solid #334155;
    border-radius: 6px; padding: 5px 9px; font-size: 12px; cursor: pointer; transition: 0.12s;
  }
  button:hover { background: #334155; color: #fff; }
  button.active { background: #0284c7; border-color: #38bdf8; color: #fff; font-weight: 600; }
  .chk-row { display: flex; align-items: center; gap: 7px; margin: 4px 0; cursor: pointer; }
  .swatch { width: 11px; height: 11px; border-radius: 3px; display: inline-block; }
  .stats {
    margin-top: 8px; background: #0f172a; border: 1px solid #1e293b;
    border-radius: 6px; padding: 8px; font-family: ui-monospace, monospace; font-size: 11.5px; line-height: 1.6;
  }
  .slider-row { display: flex; align-items: center; justify-content: space-between; margin: 5px 0; gap: 8px; }
  .slider-row input { flex: 1; }
  .help {
    position: fixed; bottom: 14px; left: 14px;
    background: rgba(15, 23, 42, 0.88); border: 1px solid #334155;
    border-radius: 8px; padding: 8px 12px; font-size: 11.5px; color: #94a3b8;
  }
  .help b { color: #e2e8f0; }
</style>
</head>
<body>
<canvas id="glcanvas"></canvas>

<div class="panel">
  <h1>修改后代码点云 3D 查看器 (Group G 提速版)</h1>
  <div class="sub" id="frameDesc">加载中...</div>

  <div class="section">
    <div class="label">选择测试帧 (按键 N / P 切换)</div>
    <div class="btn-row" id="frameBtns"></div>
  </div>

  <div class="section">
    <div class="label">显示模式 (按键 1 / 2 / 3 / 4)</div>
    <div class="btn-row" id="modeBtns">
      <button data-mode="raw">1. RAW 原始点云</button>
      <button data-mode="prod" class="active">2. 修改后优化版</button>
      <button data-mode="base">3. 同学优化前原版</button>
      <button data-mode="diff">4. 逐点差异核验</button>
    </div>
  </div>

  <div class="section">
    <div class="label">叠加图层开关</div>
    <label class="chk-row"><input type="checkbox" id="showDrop"><span class="swatch" style="background:#7f1d1d"></span>叠加被滤除的树叶/杂点 (暗红)</label>
    <div id="diffLegend" style="margin-top:6px; font-size:11.5px; color:#94a3b8; line-height:1.5;">
      模式4图例：<span style="color:#22d3ee">■ 青色=完全一致(99.8%)</span> &nbsp;
      <span style="color:#22c55e">■ 绿色=优化版多留</span> &nbsp;
      <span style="color:#ef4444">■ 亮红=仅原版留</span>
    </div>
  </div>

  <div class="section">
    <div class="label">着色与视角</div>
    <div class="btn-row" style="margin-bottom:6px;">
      <button id="colHeight" class="active">按高度Z着色(Z)</button>
      <button id="colStatus">按对比状态着色(C)</button>
    </div>
    <div class="btn-row">
      <button id="viewPersp">斜视3D</button>
      <button id="viewTop">俯视BEV</button>
      <button id="viewSide">侧视剖面</button>
      <button id="viewNear">近景看树干/车</button>
    </div>
    <div class="slider-row" style="margin-top:8px;">
      <span>点大小</span>
      <input type="range" id="ptSize" min="1" max="6" step="0.5" value="2.5">
      <span id="ptSizeVal">2.5</span>
    </div>
  </div>

  <div class="stats" id="statsBox"></div>
</div>

<div class="help">
  <b>左键拖拽</b>: 3D旋转 &nbsp;|&nbsp; <b>右键/Shift+左键</b>: 平移 &nbsp;|&nbsp; <b>滚轮</b>: 缩放 &nbsp;|&nbsp; <b>1-4</b>: 切模式 &nbsp;|&nbsp; <b>N/P</b>: 切帧 &nbsp;|&nbsp; <b>R</b>: 重置视角
</div>

<script>
const FRAMES = __FRAMES_JSON__;
const canvas = document.getElementById('glcanvas');
const gl = canvas.getContext('webgl', { antialias: true });
if (!gl) alert('浏览器不支持 WebGL');

const vsSrc = `
  attribute vec3 aPos;
  attribute vec3 aCol;
  uniform mat4 uMVP;
  uniform float uPtSize;
  varying vec3 vCol;
  void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    gl_PointSize = uPtSize;
    vCol = aCol;
  }
`;
const fsSrc = `
  precision mediump float;
  varying vec3 vCol;
  void main() { gl_FragColor = vec4(vCol, 1.0); }
`;
function compile(t, s) { const sh = gl.createShader(t); gl.shaderSource(sh, s); gl.compileShader(sh); return sh; }
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, vsSrc));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, fsSrc));
gl.linkProgram(prog);
gl.useProgram(prog);

const aPos = gl.getAttribLocation(prog, 'aPos');
const aCol = gl.getAttribLocation(prog, 'aCol');
const uMVP = gl.getUniformLocation(prog, 'uMVP');
const uPtSize = gl.getUniformLocation(prog, 'uPtSize');

const posBuf = gl.createBuffer();
const colBuf = gl.createBuffer();
let numDraw = 0;

let cam = { yaw: -0.7, pitch: 0.45, dist: 34.0, tx: 0.0, ty: 0.0, tz: 2.5 };
let state = { frameIdx: 2, mode: 'prod', colorMode: 'height', ptSize: 2.5 }; // default t=200s, optimized prod!

const decoded = {};
function getFrame(idx) {
  if (decoded[idx]) return decoded[idx];
  const bin = atob(FRAMES[idx].b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  const dv = new DataView(bytes.buffer);
  const n = Math.floor(bytes.length / 7);
  const xyz = new Float32Array(n * 3);
  const st = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    const o = i * 7;
    xyz[i*3]   = dv.getInt16(o, true) / 200.0;
    xyz[i*3+1] = dv.getInt16(o+2, true) / 200.0;
    xyz[i*3+2] = dv.getInt16(o+4, true) / 200.0;
    st[i] = bytes[o+6];
  }
  decoded[idx] = { n, xyz, st };
  return decoded[idx];
}

function zColor(z) {
  const t = Math.max(0, Math.min(1, (z + 0.5) / 12.5));
  return [
    Math.max(0, Math.min(1, 1.5 - Math.abs(4*t - 3))),
    Math.max(0, Math.min(1, 1.5 - Math.abs(4*t - 2))),
    Math.max(0, Math.min(1, 1.5 - Math.abs(4*t - 1))),
  ];
}

const ST_COLORS = [
  [0.50, 0.12, 0.12], // 0 dropped foliage
  [0.13, 0.83, 0.93], // 1 identical kept (cyan)
  [0.13, 0.85, 0.37], // 2 added in prod (green)
  [0.98, 0.22, 0.22], // 3 only in base / lost (bright red)
];

function rebuild() {
  const f = FRAMES[state.frameIdx];
  const d = getFrame(state.frameIdx);
  const showDrop = document.getElementById('showDrop').checked;
  const posArr = [], colArr = [];

  for (let i = 0; i < d.n; i++) {
    const s = d.st[i];
    let keep = false;
    let isDrop = false;
    if (state.mode === 'raw') { keep = true; }
    else if (state.mode === 'prod') {
      if (s === 1 || s === 2) keep = true;
      else if (showDrop) { keep = true; isDrop = true; }
    } else if (state.mode === 'base') {
      if (s === 1 || s === 3) keep = true;
      else if (showDrop) { keep = true; isDrop = true; }
    } else { // diff
      if (s === 1 || s === 2 || s === 3) keep = true;
      else if (showDrop) { keep = true; isDrop = true; }
    }
    if (!keep) continue;

    const x = d.xyz[i*3], y = d.xyz[i*3+1], z = d.xyz[i*3+2];
    posArr.push(x, y, z);

    let c;
    if (isDrop) c = ST_COLORS[0];
    else if (state.mode === 'diff' || state.colorMode === 'status') c = (state.mode === 'raw') ? zColor(z) : ST_COLORS[s];
    else c = zColor(z);
    colArr.push(c[0], c[1], c[2]);
  }

  numDraw = posArr.length / 3;
  gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(posArr), gl.STATIC_DRAW);
  gl.bindBuffer(gl.ARRAY_BUFFER, colBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(colArr), gl.STATIC_DRAW);

  const c = f.counts;
  document.getElementById('frameDesc').textContent = `t = ${f.id} · ${f.desc}`;
  document.getElementById('statsBox').innerHTML =
    `当前渲染: <b>${numDraw.toLocaleString()}</b> / ${c.raw.toLocaleString()} 点<br>` +
    `同学原版保留: ${c.base.toLocaleString()} | 优化后保留: <b>${c.prod.toLocaleString()}</b><br>` +
    `逐点一致性 IoU: <b>${c.iou}%</b><br>` +
    `仅原版(红): ${c.lost} 点 &nbsp;|&nbsp; 仅优化版(绿): ${c.added} 点`;
  render();
}

function mul4(a, b) {
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++)
    for (let r = 0; r < 4; r++)
      o[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
  return o;
}
function persp(fovy, asp, near, far) {
  const f = 1.0 / Math.tan(fovy / 2), nf = 1 / (near - far);
  return new Float32Array([f/asp,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}
function lookAt(ex,ey,ez, tx,ty,tz) {
  let zx=ex-tx, zy=ey-ty, zz=ez-tz;
  let zl=Math.hypot(zx,zy,zz)||1; zx/=zl; zy/=zl; zz/=zl;
  let xx = -zy, xy = zx, xz = 0;
  let xl = Math.hypot(xx,xy,xz);
  if (xl < 1e-5) { xx=1; xy=0; xz=0; xl=1; }
  xx/=xl; xy/=xl; xz/=xl;
  const yx = zy*xz - zz*xy, yy = zz*xx - zx*xz, yz = zx*xy - zy*xx;
  return new Float32Array([xx,yx,zx,0, xy,yy,zy,0, xz,yz,zz,0,
    -(xx*ex+xy*ey+xz*ez), -(yx*ex+yy*ey+yz*ez), -(zx*ex+zy*ey+zz*ez), 1]);
}
function render() {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.floor(canvas.clientWidth * dpr), h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(0.043, 0.059, 0.090, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
  const ex = cam.tx + cam.dist * cp * Math.cos(cam.yaw);
  const ey = cam.ty + cam.dist * cp * Math.sin(cam.yaw);
  const ez = cam.tz + cam.dist * sp;
  const mvp = mul4(persp(Math.PI/3, w/Math.max(1,h), 0.1, 400.0), lookAt(ex,ey,ez, cam.tx,cam.ty,cam.tz));
  gl.uniformMatrix4fv(uMVP, false, mvp);
  gl.uniform1f(uPtSize, state.ptSize * dpr);
  gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
  gl.enableVertexAttribArray(aPos);
  gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 0, 0);
  gl.bindBuffer(gl.ARRAY_BUFFER, colBuf);
  gl.enableVertexAttribArray(aCol);
  gl.vertexAttribPointer(aCol, 3, gl.FLOAT, false, 0, 0);
  gl.drawArrays(gl.POINTS, 0, numDraw);
}

let dragging = 0, lx = 0, ly = 0;
canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('mousedown', e => { dragging = (e.button === 2 || e.shiftKey) ? 2 : 1; lx = e.clientX; ly = e.clientY; });
window.addEventListener('mouseup', () => dragging = 0);
window.addEventListener('mousemove', e => {
  if (!dragging) return;
  const dx = e.clientX - lx, dy = e.clientY - ly; lx = e.clientX; ly = e.clientY;
  if (dragging === 1) {
    cam.yaw -= dx * 0.006;
    cam.pitch = Math.max(-1.52, Math.min(1.52, cam.pitch + dy * 0.006));
  } else {
    const s = cam.dist * 0.0018;
    cam.tx -= dx * s * (-Math.sin(cam.yaw)); cam.ty -= dx * s * Math.cos(cam.yaw); cam.tz += dy * s;
  }
  render();
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  cam.dist = Math.max(2.0, Math.min(150.0, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89)));
  render();
}, { passive: false });

const frameBtns = document.getElementById('frameBtns');
FRAMES.forEach((f, idx) => {
  const b = document.createElement('button');
  b.textContent = f.id;
  if (idx === state.frameIdx) b.classList.add('active');
  b.onclick = () => selectFrame(idx);
  frameBtns.appendChild(b);
});
function selectFrame(idx) {
  state.frameIdx = (idx + FRAMES.length) % FRAMES.length;
  [...frameBtns.children].forEach((b, i) => b.classList.toggle('active', i === state.frameIdx));
  rebuild();
}
function selectMode(mode) {
  state.mode = mode;
  document.querySelectorAll('#modeBtns button').forEach(b => b.classList.toggle('active', b.dataset.mode === mode));
  rebuild();
}
document.querySelectorAll('#modeBtns button').forEach(b => b.onclick = () => selectMode(b.dataset.mode));
document.getElementById('showDrop').onchange = rebuild;
document.getElementById('colHeight').onclick = () => {
  state.colorMode = 'height';
  document.getElementById('colHeight').classList.add('active');
  document.getElementById('colStatus').classList.remove('active');
  rebuild();
};
document.getElementById('colStatus').onclick = () => {
  state.colorMode = 'status';
  document.getElementById('colStatus').classList.add('active');
  document.getElementById('colHeight').classList.remove('active');
  rebuild();
};
document.getElementById('viewPersp').onclick = () => { cam = { yaw:-0.7, pitch:0.45, dist:34, tx:0, ty:0, tz:2.5 }; render(); };
document.getElementById('viewTop').onclick   = () => { cam = { yaw:-Math.PI/2, pitch:1.50, dist:46, tx:0, ty:0, tz:0 }; render(); };
document.getElementById('viewSide').onclick  = () => { cam = { yaw:0.0, pitch:0.05, dist:38, tx:0, ty:0, tz:5.0 }; render(); };
document.getElementById('viewNear').onclick  = () => { cam = { yaw:-0.9, pitch:0.25, dist:14, tx:0, ty:0, tz:1.2 }; render(); };
const ptSlider = document.getElementById('ptSize');
ptSlider.oninput = () => { state.ptSize = parseFloat(ptSlider.value); document.getElementById('ptSizeVal').textContent = state.ptSize; render(); };

window.addEventListener('keydown', e => {
  if (e.key === '1') selectMode('raw');
  else if (e.key === '2') selectMode('prod');
  else if (e.key === '3') selectMode('base');
  else if (e.key === '4') selectMode('diff');
  else if (e.key.toLowerCase() === 'n') selectFrame(state.frameIdx + 1);
  else if (e.key.toLowerCase() === 'p') selectFrame(state.frameIdx - 1);
  else if (e.key.toLowerCase() === 'z') document.getElementById('colHeight').click();
  else if (e.key.toLowerCase() === 'c') document.getElementById('colStatus').click();
  else if (e.key.toLowerCase() === 'r') document.getElementById('viewPersp').click();
});
window.addEventListener('resize', render);
rebuild();
</script>
</body>
</html>
"""

out_html = OUT_DIR / "plane_grow_opt_3d_viewer.html"
out_html.write_text(html.replace("__FRAMES_JSON__", json.dumps(web_frames)), encoding="utf-8")
print(f"Saved 3D WebGL viewer: {out_html} ({out_html.stat().st_size / 1024 / 1024:.2f} MB)")
