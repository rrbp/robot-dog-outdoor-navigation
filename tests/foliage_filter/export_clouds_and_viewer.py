#!/usr/bin/env python3
"""Export verified filtered point clouds (.ply, .pcd) from /home/zhaolab/outdoor_navigation/logs/lio_crop_viz_20261124/
and build a self-contained zero-dependency 60-FPS WebGL 3D interactive viewer (foliage_3d_viewer.html)."""
import base64
import json
import os
import struct
from pathlib import Path
import numpy as np

RAW_DIR = Path("/home/zhaolab/outdoor_navigation/logs/lio_crop_viz_20261124")
LBL_DIR = Path("/home/zhaolab/outdoor_navigation/tests/foliage_filter/out")
OUT_DIR = Path("/home/zhaolab/outdoor_navigation/tests/foliage_filter/clouds")
OUT_DIR.mkdir(parents=True, exist_ok=True)

FRAMES = ["60s", "120s", "200s", "280s", "360s", "500s", "620s"]
FRAME_DESC = {
    "60s": "林荫路 + 两侧停放电动车 + 密树冠",
    "120s": "开阔广场 + 远方白楼 + 停放汽车",
    "200s": "茂密林荫路 + 树后远方高楼墙面",
    "280s": "近处黑色SUV + 围挡 + 右侧高楼",
    "360s": "近处绿色SUV + 绿色围挡 + 上方树冠",
    "500s": "重度顶冠(70%树叶) + 树干 + 远楼",
    "620s": "成排停放电动车 + 密树冠 + 右侧墙面",
}

RAW_DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("ring", "<u2"), ("pad", "<u2")])

# RGB uint8 colors per semantic channel
CH_RGB = {
    0: (140, 32, 32),    # Dropped foliage (dark red)
    1: (59, 130, 246),   # Ground (blue)
    2: (34, 211, 238),   # 2D Plane (cyan)
    3: (250, 204, 21),   # 1D Trunk/Pole (yellow)
    4: (249, 115, 22),   # Low Solid Object: Car/E-Bike (orange)
}


def z_to_rgb_u8(z: np.ndarray) -> np.ndarray:
    t = np.clip((z + 0.5) / 12.5, 0.0, 1.0)
    r = np.clip(1.5 - np.abs(4.0 * t - 3.0), 0.0, 1.0)
    g = np.clip(1.5 - np.abs(4.0 * t - 2.0), 0.0, 1.0)
    b = np.clip(1.5 - np.abs(4.0 * t - 1.0), 0.0, 1.0)
    return (np.stack([r, g, b], axis=-1) * 255.0).astype(np.uint8)


def labels_to_rgb_u8(lbl: np.ndarray) -> np.ndarray:
    rgb = np.zeros((len(lbl), 3), dtype=np.uint8)
    for k, c in CH_RGB.items():
        rgb[lbl == k] = c
    return rgb


def write_ply_binary(path: Path, xyz: np.ndarray, rgb: np.ndarray):
    n = len(xyz)
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"element vertex {n}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "end_header\n"
    ).encode("ascii")
    dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                   ("r", "u1"), ("g", "u1"), ("b", "u1")])
    rec = np.empty(n, dtype=dt)
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec["r"], rec["g"], rec["b"] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    with open(path, "wb") as f:
        f.write(header)
        f.write(rec.tobytes())


def write_pcd_binary(path: Path, xyz: np.ndarray, rgb: np.ndarray, labels: np.ndarray):
    n = len(xyz)
    # Standard PCL binary PCD with x y z rgb label (compatible with CloudCompare, Open3D, PCL, RViz2)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z rgb label\n"
        "SIZE 4 4 4 4 4\n"
        "TYPE F F F F U\n"
        "COUNT 1 1 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    rgb_u32 = (rgb[:, 0].astype(np.uint32) << 16) | (rgb[:, 1].astype(np.uint32) << 8) | rgb[:, 2].astype(np.uint32)
    rgb_f32 = rgb_u32.view(np.float32)
    dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4"), ("label", "<u4")])
    rec = np.empty(n, dtype=dt)
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec["rgb"] = rgb_f32
    rec["label"] = labels.astype(np.uint32)
    with open(path, "wb") as f:
        f.write(header)
        f.write(rec.tobytes())


def main():
    web_frames = []
    summary_rows = []

    for fr in FRAMES:
        raw = np.fromfile(RAW_DIR / f"raw_{fr}.bin", dtype=RAW_DT)
        xyz_all = np.stack([raw["x"], raw["y"], raw["z"]], axis=-1)
        valid = np.sum(xyz_all * xyz_all, axis=1) >= 0.25

        lbl_full = np.fromfile(LBL_DIR / f"lbl_{fr}_v2_full.bin", dtype=np.uint8)
        lbl_dual = np.fromfile(LBL_DIR / f"lbl_{fr}_v2_dual.bin", dtype=np.uint8)

        xyz_v = xyz_all[valid]
        lf_v = lbl_full[valid]
        ld_v = lbl_dual[valid]

        # 1. RAW valid cloud
        rgb_raw = z_to_rgb_u8(xyz_v[:, 2])
        write_ply_binary(OUT_DIR / f"frame_{fr}_raw.ply", xyz_v, rgb_raw)
        write_pcd_binary(OUT_DIR / f"frame_{fr}_raw.pcd", xyz_v, rgb_raw, np.zeros(len(xyz_v), dtype=np.uint8))

        # 2. Filtered FULL 4-channel cloud (Ground + Plane + Trunk + Car/E-bike)
        m_full = lf_v > 0
        xyz_f = xyz_v[m_full]
        rgb_f = labels_to_rgb_u8(lf_v[m_full])
        write_ply_binary(OUT_DIR / f"frame_{fr}_filtered_full.ply", xyz_f, rgb_f)
        write_pcd_binary(OUT_DIR / f"frame_{fr}_filtered_full.pcd", xyz_f, rgb_f, lf_v[m_full])

        # 3. Filtered DUAL 3-channel cloud (Ground + Plane + Trunk)
        m_dual = ld_v > 0
        xyz_d = xyz_v[m_dual]
        rgb_d = labels_to_rgb_u8(ld_v[m_dual])
        write_ply_binary(OUT_DIR / f"frame_{fr}_filtered_dual.ply", xyz_d, rgb_d)
        write_pcd_binary(OUT_DIR / f"frame_{fr}_filtered_dual.pcd", xyz_d, rgb_d, ld_v[m_dual])

        # 4. Comparison overlay cloud (Kept=Channel color, Dropped foliage=Dark Red)
        rgb_cmp = labels_to_rgb_u8(lf_v)
        write_ply_binary(OUT_DIR / f"frame_{fr}_compare_keep_vs_drop.ply", xyz_v, rgb_cmp)

        # Pack compact quantized binary for standalone WebGL HTML viewer (int16 xyz*200 + uint8 packed labels)
        qxyz = np.clip(np.round(xyz_v * 200.0), -32767, 32767).astype("<i2")
        packed_lbl = (lf_v | (ld_v << 4)).astype(np.uint8)
        buf = bytearray(len(xyz_v) * 7)
        # Interleave 6 bytes xyz + 1 byte label
        dt_pack = np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("l", "u1")])
        rec_p = np.empty(len(xyz_v), dtype=dt_pack)
        rec_p["x"], rec_p["y"], rec_p["z"] = qxyz[:, 0], qxyz[:, 1], qxyz[:, 2]
        rec_p["l"] = packed_lbl
        b64 = base64.b64encode(rec_p.tobytes()).decode("ascii")

        z6_raw = int((xyz_v[:, 2] > 6.0).sum())
        z6_kept = int(((xyz_v[:, 2] > 6.0) & m_full).sum())
        z6_cut = 100.0 * (1.0 - z6_kept / max(1, z6_raw))
        counts = {
            "raw": int(len(xyz_v)),
            "full": int(m_full.sum()),
            "dual": int(m_dual.sum()),
            "gnd": int((lf_v == 1).sum()),
            "pln": int((lf_v == 2).sum()),
            "trk": int((lf_v == 3).sum()),
            "obj": int((lf_v == 4).sum()),
            "z6_cut": round(z6_cut, 1),
        }
        web_frames.append({"id": fr, "desc": FRAME_DESC[fr], "counts": counts, "b64": b64})
        summary_rows.append((fr, counts))
        print(f"Exported frame {fr}: raw={counts['raw']} full={counts['full']} dual={counts['dual']} z6_cut={counts['z6_cut']}%")

    # Generate standalone zero-dependency 60FPS WebGL 3D Viewer HTML
    html_template = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>JT128 点云去树叶 3D 交互对比查看器 (outdoor_navigation)</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0b0f17; color: #e2e8f0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; overflow: hidden; user-select: none; }
  #glcanvas { width: 100vw; height: 100vh; display: block; cursor: grab; }
  #glcanvas:active { cursor: grabbing; }
  .panel {
    position: fixed; top: 14px; left: 14px; width: 320px;
    background: rgba(15, 23, 42, 0.90); border: 1px solid #334155;
    border-radius: 10px; padding: 14px; backdrop-filter: blur(8px);
    box-shadow: 0 10px 30px rgba(0,0,0,0.5); font-size: 13px;
  }
  .panel h1 { font-size: 15px; font-weight: 700; color: #38bdf8; margin-bottom: 4px; }
  .panel .sub { font-size: 11px; color: #94a3b8; margin-bottom: 10px; }
  .section { margin-top: 10px; padding-top: 10px; border-top: 1px solid #1e293b; }
  .label { font-size: 11px; color: #94a3b8; text-transform: uppercase; letter-spacing: 0.5px; margin-bottom: 6px; font-weight: 600; }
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
    border-radius: 6px; padding: 8px; font-family: ui-monospace, monospace; font-size: 11.5px; line-height: 1.55;
  }
  .slider-row { display: flex; align-items: center; justify-content: space-between; margin: 5px 0; gap: 8px; }
  .slider-row input { flex: 1; }
  .help {
    position: fixed; bottom: 14px; left: 14px;
    background: rgba(15, 23, 42, 0.85); border: 1px solid #334155;
    border-radius: 8px; padding: 8px 12px; font-size: 11.5px; color: #94a3b8;
  }
  .help b { color: #e2e8f0; }
</style>
</head>
<body>
<canvas id="glcanvas"></canvas>

<div class="panel">
  <h1>JT128 点云去树叶 3D 查看器</h1>
  <div class="sub" id="frameDesc">加载中...</div>

  <div class="section">
    <div class="label">选择测试帧 (按键 N / P 切换)</div>
    <div class="btn-row" id="frameBtns"></div>
  </div>

  <div class="section">
    <div class="label">滤波模式 (按键 1 / 2 / 3 / 4)</div>
    <div class="btn-row" id="modeBtns">
      <button data-mode="raw">1. RAW 原始</button>
      <button data-mode="full" class="active">2. 去树叶(全4通道)</button>
      <button data-mode="dual">3. 仅平面+树干</button>
      <button data-mode="compare">4. 叠加对比(红=删)</button>
    </div>
  </div>

  <div class="section">
    <div class="label">独立通道开关 (实时勾选验证)</div>
    <label class="chk-row"><input type="checkbox" id="ch1" checked><span class="swatch" style="background:#3b82f6"></span>路面 / 地面 (Ground)</label>
    <label class="chk-row"><input type="checkbox" id="ch2" checked><span class="swatch" style="background:#22d3ee"></span>墙面 / 围挡 / 远楼 (Plane)</label>
    <label class="chk-row"><input type="checkbox" id="ch3" checked><span class="swatch" style="background:#facc15"></span>树干 / 灯杆 / 立柱 (Trunk)</label>
    <label class="chk-row"><input type="checkbox" id="ch4" checked><span class="swatch" style="background:#f97316"></span>汽车 / 电动车曲面 (LowObj)</label>
    <label class="chk-row"><input type="checkbox" id="ch0"><span class="swatch" style="background:#991b1b"></span>显示被删树叶 (Dropped)</label>
  </div>

  <div class="section">
    <div class="label">着色与视角</div>
    <div class="btn-row" style="margin-bottom:6px;">
      <button id="colChannel" class="active">按语义通道(C)</button>
      <button id="colHeight">按高度Z(Z)</button>
    </div>
    <div class="btn-row">
      <button id="viewPersp">斜视3D</button>
      <button id="viewTop">俯视BEV</button>
      <button id="viewSide">侧视剖面</button>
      <button id="viewNear">近景细节</button>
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
  <b>鼠标左键拖拽</b>: 3D旋转 &nbsp;|&nbsp; <b>右键/Shift+左键</b>: 平移 &nbsp;|&nbsp; <b>滚轮</b>: 缩放 &nbsp;|&nbsp; <b>1-4</b>: 切模式 &nbsp;|&nbsp; <b>N/P</b>: 切帧 &nbsp;|&nbsp; <b>R</b>: 重置视角
</div>

<script>
const FRAMES = __FRAMES_JSON__;

const canvas = document.getElementById('glcanvas');
const gl = canvas.getContext('webgl', { antialias: true, preserveDrawingBuffer: false });
if (!gl) { alert('浏览器不支持 WebGL'); }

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
  void main() {
    gl_FragColor = vec4(vCol, 1.0);
  }
`;

function compile(type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  return s;
}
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

// Camera state (spherical orbit around target)
let cam = { yaw: -0.7, pitch: 0.45, dist: 34.0, tx: 0.0, ty: 0.0, tz: 2.5 };
let state = { frameIdx: 2, mode: 'full', colorMode: 'channel', ptSize: 2.5 }; // default 200s!

// Decode cache
const decoded = {};
function getFrameData(idx) {
  if (decoded[idx]) return decoded[idx];
  const binStr = atob(FRAMES[idx].b64);
  const bytes = new Uint8Array(binStr.length);
  for (let i = 0; i < binStr.length; i++) bytes[i] = binStr.charCodeAt(i);
  const dv = new DataView(bytes.buffer);
  const n = Math.floor(bytes.length / 7);
  const xyz = new Float32Array(n * 3);
  const lf = new Uint8Array(n);
  const ld = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    const o = i * 7;
    xyz[i*3]   = dv.getInt16(o, true) / 200.0;
    xyz[i*3+1] = dv.getInt16(o+2, true) / 200.0;
    xyz[i*3+2] = dv.getInt16(o+4, true) / 200.0;
    const p = bytes[o+6];
    lf[i] = p & 0x0f;
    ld[i] = (p >> 4) & 0x0f;
  }
  decoded[idx] = { n, xyz, lf, ld };
  return decoded[idx];
}

const CH_COLORS = [
  [0.55, 0.14, 0.14], // 0 dropped
  [0.23, 0.51, 0.96], // 1 ground
  [0.13, 0.83, 0.93], // 2 plane
  [0.98, 0.80, 0.08], // 3 trunk
  [0.98, 0.45, 0.09], // 4 low_obj
];

function zColor(z) {
  const t = Math.max(0, Math.min(1, (z + 0.5) / 12.5));
  return [
    Math.max(0, Math.min(1, 1.5 - Math.abs(4*t - 3))),
    Math.max(0, Math.min(1, 1.5 - Math.abs(4*t - 2))),
    Math.max(0, Math.min(1, 1.5 - Math.abs(4*t - 1))),
  ];
}

function rebuildCloud() {
  const fmeta = FRAMES[state.frameIdx];
  const d = getFrameData(state.frameIdx);
  const showCh = [
    document.getElementById('ch0').checked,
    document.getElementById('ch1').checked,
    document.getElementById('ch2').checked,
    document.getElementById('ch3').checked,
    document.getElementById('ch4').checked,
  ];

  const posArr = [];
  const colArr = [];
  const lblArr = (state.mode === 'dual') ? d.ld : d.lf;

  for (let i = 0; i < d.n; i++) {
    const lbl = lblArr[i];
    let keep = false;
    if (state.mode === 'raw') keep = true;
    else if (state.mode === 'compare') keep = (lbl === 0) ? true : showCh[lbl];
    else keep = showCh[lbl];
    if (!keep) continue;

    const x = d.xyz[i*3], y = d.xyz[i*3+1], z = d.xyz[i*3+2];
    posArr.push(x, y, z);

    let c;
    if (state.mode === 'raw' || state.colorMode === 'height') {
      c = (state.mode !== 'raw' && lbl === 0) ? CH_COLORS[0] : zColor(z);
    } else {
      c = CH_COLORS[lbl];
    }
    colArr.push(c[0], c[1], c[2]);
  }

  numDraw = posArr.length / 3;
  gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(posArr), gl.STATIC_DRAW);
  gl.bindBuffer(gl.ARRAY_BUFFER, colBuf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(colArr), gl.STATIC_DRAW);

  const c = fmeta.counts;
  document.getElementById('frameDesc').textContent = `t = ${fmeta.id} · ${fmeta.desc}`;
  document.getElementById('statsBox').innerHTML =
    `当前渲染点数: <b>${numDraw.toLocaleString()}</b> / ${c.raw.toLocaleString()}<br>` +
    `全4通道保留: <b>${c.full.toLocaleString()}</b> (${(100*c.full/c.raw).toFixed(1)}%)<br>` +
    `地面:${c.gnd} 平面:${c.pln} 树干:${c.trk} 车/电:${c.obj}<br>` +
    `z&gt;6m 滤除率: <b>${c.z6_cut}%</b> (保留高楼墙面)`;
  render();
}

// Matrix math (column-major)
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
  // up = (0,0,1)
  let xx = 0*zz - 1*zy, xy = 1*zx - 0*zz, xz = 0*zy - 0*zx;
  let xl = Math.hypot(xx,xy,xz);
  if (xl < 1e-5) { xx=1; xy=0; xz=0; xl=1; }
  xx/=xl; xy/=xl; xz/=xl;
  const yx = zy*xz - zz*xy, yy = zz*xx - zx*xz, yz = zx*xy - zy*xx;
  return new Float32Array([
    xx, yx, zx, 0,
    xy, yy, zy, 0,
    xz, yz, zz, 0,
    -(xx*ex+xy*ey+xz*ez), -(yx*ex+yy*ey+yz*ez), -(zx*ex+zy*ey+zz*ez), 1
  ]);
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

// Mouse interaction
let dragging = 0, lx = 0, ly = 0;
canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('mousedown', e => {
  dragging = (e.button === 2 || e.shiftKey) ? 2 : 1;
  lx = e.clientX; ly = e.clientY;
});
window.addEventListener('mouseup', () => dragging = 0);
window.addEventListener('mousemove', e => {
  if (!dragging) return;
  const dx = e.clientX - lx, dy = e.clientY - ly;
  lx = e.clientX; ly = e.clientY;
  if (dragging === 1) {
    cam.yaw -= dx * 0.006;
    cam.pitch = Math.max(-1.52, Math.min(1.52, cam.pitch + dy * 0.006));
  } else {
    const s = cam.dist * 0.0018;
    const rx = -Math.sin(cam.yaw), ry = Math.cos(cam.yaw);
    cam.tx -= dx * s * rx; cam.ty -= dx * s * ry;
    cam.tz += dy * s;
  }
  render();
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  cam.dist = Math.max(2.0, Math.min(150.0, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89)));
  render();
}, { passive: false });

// UI wiring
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
  rebuildCloud();
}

function selectMode(mode) {
  state.mode = mode;
  document.querySelectorAll('#modeBtns button').forEach(b => b.classList.toggle('active', b.dataset.mode === mode));
  document.getElementById('ch0').checked = (mode === 'compare');
  if (mode === 'dual') document.getElementById('ch4').checked = false;
  else if (mode === 'full') document.getElementById('ch4').checked = true;
  rebuildCloud();
}

document.querySelectorAll('#modeBtns button').forEach(b => b.onclick = () => selectMode(b.dataset.mode));
['ch0','ch1','ch2','ch3','ch4'].forEach(id => document.getElementById(id).onchange = rebuildCloud);

document.getElementById('colChannel').onclick = () => {
  state.colorMode = 'channel';
  document.getElementById('colChannel').classList.add('active');
  document.getElementById('colHeight').classList.remove('active');
  rebuildCloud();
};
document.getElementById('colHeight').onclick = () => {
  state.colorMode = 'height';
  document.getElementById('colHeight').classList.add('active');
  document.getElementById('colChannel').classList.remove('active');
  rebuildCloud();
};

document.getElementById('viewPersp').onclick = () => { cam = { yaw:-0.7, pitch:0.45, dist:34, tx:0, ty:0, tz:2.5 }; render(); };
document.getElementById('viewTop').onclick   = () => { cam = { yaw:-Math.PI/2, pitch:1.50, dist:46, tx:0, ty:0, tz:0 }; render(); };
document.getElementById('viewSide').onclick  = () => { cam = { yaw:0.0, pitch:0.05, dist:38, tx:0, ty:0, tz:5.0 }; render(); };
document.getElementById('viewNear').onclick  = () => { cam = { yaw:-0.9, pitch:0.30, dist:16, tx:0, ty:0, tz:1.2 }; render(); };

const ptSlider = document.getElementById('ptSize');
ptSlider.oninput = () => { state.ptSize = parseFloat(ptSlider.value); document.getElementById('ptSizeVal').textContent = state.ptSize; render(); };

window.addEventListener('keydown', e => {
  if (e.key === '1') selectMode('raw');
  else if (e.key === '2') selectMode('full');
  else if (e.key === '3') selectMode('dual');
  else if (e.key === '4') selectMode('compare');
  else if (e.key.toLowerCase() === 'n') selectFrame(state.frameIdx + 1);
  else if (e.key.toLowerCase() === 'p') selectFrame(state.frameIdx - 1);
  else if (e.key.toLowerCase() === 'c') document.getElementById('colChannel').click();
  else if (e.key.toLowerCase() === 'z') document.getElementById('colHeight').click();
  else if (e.key.toLowerCase() === 'r') document.getElementById('viewPersp').click();
});
window.addEventListener('resize', render);

rebuildCloud();
</script>
</body>
</html>
"""
    html_out = html_template.replace("__FRAMES_JSON__", json.dumps(web_frames))
    viewer_path = OUT_DIR / "foliage_3d_viewer.html"
    viewer_path.write_text(html_out, encoding="utf-8")
    print(f"\nWrote standalone 3D WebGL viewer: {viewer_path} ({viewer_path.stat().st_size / 1024 / 1024:.2f} MB)")


if __name__ == "__main__":
    main()
