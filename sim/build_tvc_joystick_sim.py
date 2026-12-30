import base64
import json
import math
import os
import sys
import numpy as np
from build123d import *

ROOT = r"c:\Cherry's projects\Solid Motor VTOL Rocket"
OUT_HTML = os.path.join(ROOT, "media", "tvc_v3_3_joystick_sim.html")
os.makedirs(os.path.dirname(OUT_HTML), exist_ok=True)

if os.path.join(ROOT, "sim") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "sim"))

import build_tvc_v3_3_cad as v33

with open(os.path.join(ROOT, "data", "tvc_paddle_analysis.json"), "r", encoding="utf-8") as f:
    analysis = json.load(f)

p_wide = v33.paddle_pin_xz(-20.0)
p58 = v33.paddle_pin_xz(58.0)
d_wide = math.hypot(p_wide[0] - v33.SERVO_SHAFT_X, p_wide[1] - v33.SERVO_SHAFT_Z)
d_58 = math.hypot(p58[0] - v33.SERVO_SHAFT_X, p58[1] - v33.SERVO_SHAFT_Z)
ROD_LEN = round((d_wide + d_58) / 2.0 - 0.1, 1)

# Mathematical pin-frame verification
rx_m20, rz_m20 = v33.rot_y(v33.PIN_DX, v33.PIN_DZ, -20.0)
rx0, rz0 = v33.rot_y(v33.PIN_DX, v33.PIN_DZ, 0.0)
rx58, rz58 = v33.rot_y(v33.PIN_DX, v33.PIN_DZ, 58.0)
assert abs((v33.HINGE_X + rx_m20) - 35.08) < 0.08, f"wide open pin X mismatch: {v33.HINGE_X + rx_m20}"
assert abs((v33.HINGE_Z + rz_m20) - (-10.31)) < 0.08, f"wide open pin Z mismatch: {v33.HINGE_Z + rz_m20}"
assert abs((v33.HINGE_X + rx0) - 39.23) < 0.08, f"open pin X mismatch: {v33.HINGE_X + rx0}"
assert abs((v33.HINGE_Z + rz0) - (-6.20)) < 0.08, f"open pin Z mismatch: {v33.HINGE_Z + rz0}"
assert abs((v33.HINGE_X + rx58) - 41.0) < 0.05, f"closed pin X mismatch: {v33.HINGE_X + rx58}"
assert abs((v33.HINGE_Z + rz58) - 10.0) < 0.05, f"closed pin Z mismatch: {v33.HINGE_Z + rz58}"


def build_local_bar(length, width, thick, pin_r, y_center):
    with BuildPart() as p:
        with BuildSketch(Plane.XZ.offset(-y_center)):
            with Locations((length / 2.0, 0.0)):
                SlotOverall(length + width, width)
        extrude(amount=thick / 2.0, both=True)
        for sx in (0.0, length):
            with Locations((sx, y_center, 0.0)):
                Cylinder(pin_r + 0.1, thick + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    return p.part


def build_local_pin(radius, length, y_center):
    with BuildPart() as p:
        with Locations((0.0, y_center, 0.0)):
            Cylinder(radius, length, rotation=(90, 0, 0))
    return p.part


def shape_to_b64_mesh(shape, tol=0.12):
    verts, tris = shape.tessellate(tol)
    v = np.array([[pt.X, pt.Y, pt.Z] for pt in verts], dtype=np.float32)
    t = np.array(tris, dtype=np.int32)
    p0_v = v[t[:, 0]]
    p1_v = v[t[:, 1]]
    p2_v = v[t[:, 2]]
    fn = np.cross(p1_v - p0_v, p2_v - p0_v)
    lens = np.linalg.norm(fn, axis=1, keepdims=True)
    lens[lens < 1e-9] = 1.0
    fn = fn / lens
    # Expand non-indexed triangles for crisp mechanical edges
    pos = v[t.reshape(-1)]
    nrm = np.repeat(fn, 3, axis=0)
    pos_i16 = np.clip(np.round(pos * 100.0), -32767, 32767).astype(np.int16)
    nrm_i8 = np.clip(np.round(nrm * 127.0), -127, 127).astype(np.int8)
    return {
        "n": int(len(pos_i16)),
        "p": base64.b64encode(pos_i16.tobytes()).decode("ascii"),
        "nr": base64.b64encode(nrm_i8.tobytes()).decode("ascii"),
    }


meshes = {
    "motor": shape_to_b64_mesh(v33.build_motor_aft(), tol=0.15),
    "nozzle": shape_to_b64_mesh(v33.build_nozzle(), tol=0.12),
    "hull": shape_to_b64_mesh(v33.build_hull_section(), tol=0.25),
    "crown": shape_to_b64_mesh(v33.build_hinge_crown_4x(), tol=0.12),
    "saddle": shape_to_b64_mesh(v33.build_servo_saddle_4x(), tol=0.15),
    "servo": shape_to_b64_mesh(v33.build_servo("s", 0.0), tol=0.15),
    "paddle": shape_to_b64_mesh(v33.build_paddle_local(), tol=0.10),
    "horn": shape_to_b64_mesh(build_local_bar(v33.HORN_R, 8.0, 3.2, v33.LINK_PIN_R, -4.0), tol=0.10),
    "rod": shape_to_b64_mesh(build_local_bar(ROD_LEN, 6.5, v33.ROD_THICK_Y, v33.LINK_PIN_R, 0.0), tol=0.10),
    "pin_hinge": shape_to_b64_mesh(build_local_pin(v33.HINGE_PIN_R, 30.0, 0.0), tol=0.10),
    "pin_paddle": shape_to_b64_mesh(build_local_pin(v33.LINK_PIN_R, 17.0, 0.0), tol=0.10),
    "pin_servo": shape_to_b64_mesh(build_local_pin(v33.LINK_PIN_R, 9.0, -1.7), tol=0.10),
}

params = {
    "hingeX": v33.HINGE_X,
    "hingeZ": v33.HINGE_Z,
    "pinDX": round(v33.PIN_DX, 6),
    "pinDZ": round(v33.PIN_DZ, 6),
    "servoX": v33.SERVO_SHAFT_X,
    "servoZ": v33.SERVO_SHAFT_Z,
    "hornR": v33.HORN_R,
    "rodLen": ROD_LEN,
    "sweepAvg": analysis["tvc_sweep_avg_275N"],
    "sweepPeak": analysis["tvc_sweep_peak_336N"],
}

html = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>M2 TVC v3.3 — Interactive 3D Joystick Simulator</title>
<style>
  * { box-sizing: border-box; user-select: none; }
  html, body { margin:0; height:100%; background:#0a0f16; color:#e6edf3; font-family:system-ui,-apple-system,Segoe UI,sans-serif; overflow:hidden; }
  .app { display:grid; grid-template-columns: 1fr 310px; height:100vh; }
  .view { position:relative; overflow:hidden; background:radial-gradient(circle at 50% 42%, #182332 0%, #090d14 78%); }
  canvas { width:100%; height:100%; display:block; cursor:grab; }
  canvas:active { cursor:grabbing; }
  .topbar { position:absolute; top:12px; left:14px; right:14px; display:flex; justify-content:space-between; align-items:center; pointer-events:none; gap:10px; }
  .title-card { background:#101722cc; border:1px solid #283546; border-radius:10px; padding:8px 13px; backdrop-filter:blur(6px); }
  .title-card h1 { margin:0; font-size:14px; font-weight:700; letter-spacing:0.2px; }
  .title-card p { margin:2px 0 0; font-size:11px; color:#91a0b3; }
  .badge { background:#1f6feb26; border:1px solid #58a6ff66; color:#79c0ff; font-size:11px; font-weight:700; padding:4px 10px; border-radius:99px; }
  .hud { position:absolute; left:14px; bottom:14px; background:#0e1520d9; border:1px solid #283546; border-radius:10px; padding:10px 13px; min-width:250px; font-size:11.5px; pointer-events:none; }
  .hud .grid { display:grid; grid-template-columns:1fr auto; gap:3px 16px; }
  .hud .lbl { color:#8b9bb0; }
  .hud .val { font-variant-numeric:tabular-nums; font-weight:600; color:#e6edf3; text-align:right; }
  .hud .val.hi { color:#58e6a0; }
  .hud .val.warn { color:#ffb85c; }
  .cam-bar { position:absolute; right:14px; bottom:14px; display:flex; gap:6px; }
  .panel { background:#111822; border-left:1px solid #243040; padding:14px; display:flex; flex-direction:column; gap:12px; overflow-y:auto; }
  .sec { background:#161f2c; border:1px solid #253244; border-radius:10px; padding:10px 12px; }
  .sec h2 { margin:0 0 8px; font-size:11px; text-transform:uppercase; letter-spacing:0.7px; color:#8b9bb0; display:flex; justify-content:space-between; align-items:center; }
  .joy-wrap { display:flex; flex-direction:column; align-items:center; gap:6px; }
  .joy { width:190px; height:190px; border-radius:50%; background:radial-gradient(circle,#1e2a3b 0%,#0f1620 75%); border:2px solid #304259; position:relative; touch-action:none; cursor:crosshair; }
  .joy::before, .joy::after { content:''; position:absolute; background:#2c3d52; pointer-events:none; }
  .joy::before { left:50%; top:10px; bottom:10px; width:1px; transform:translateX(-50%); }
  .joy::after { top:50%; left:10px; right:10px; height:1px; transform:translateY(-50%); }
  .joy-ring { position:absolute; left:50%; top:50%; width:95px; height:95px; border-radius:50%; border:1px dashed #3a506b; transform:translate(-50%,-50%); pointer-events:none; }
  .joy-lbl { position:absolute; font-size:9px; color:#6d8099; pointer-events:none; font-weight:700; }
  .knob { position:absolute; width:38px; height:38px; border-radius:50%; left:50%; top:50%; transform:translate(-50%,-50%); background:radial-gradient(circle at 35% 30%, #79b8ff, #1f6feb 72%); border:2px solid #c9e2ff; box-shadow:0 4px 16px #0008, 0 0 12px #1f6feb66; pointer-events:none; }
  .row { display:flex; align-items:center; justify-content:space-between; gap:8px; font-size:11.5px; margin:5px 0; }
  input[type=range] { width:100%; accent-color:#3fb950; cursor:pointer; }
  .btn-grid { display:grid; grid-template-columns:1fr 1fr; gap:6px; }
  button { background:#1d2838; color:#dce6f2; border:1px solid #314257; border-radius:7px; padding:6px 8px; font-size:11px; font-weight:600; cursor:pointer; transition:0.12s; }
  button:hover { background:#273549; border-color:#4c6687; }
  button.active { background:#1f6feb33; border-color:#58a6ff; color:#9cd0ff; }
  label.chk { display:flex; align-items:center; gap:6px; font-size:11px; color:#c2cfdf; cursor:pointer; }
  .mono { font-variant-numeric:tabular-nums; }
  .mini-grid { display:grid; grid-template-columns:1fr 1fr; gap:4px 10px; font-size:11px; color:#b8c7d9; }
</style>
</head>
<body>
<div class="app">
  <div class="view">
    <canvas id="gl"></canvas>
    <div class="topbar">
      <div class="title-card">
        <h1>M2 4-Paddle TVC v3.3 — Interactive Gimbal Simulator</h1>
        <p>Exact OpenCASCADE B-Rep geometry · Live 4-bar IK · Drag viewport to orbit · Scroll to zoom</p>
      </div>
      <div class="badge" id="modeBadge">JOYSTICK TVC + THROTTLE</div>
    </div>
    <div class="hud">
      <div class="grid">
        <span class="lbl">Axial Thrust (275 N avg)</span><span class="val hi" id="hAxial">275.0 N (100%)</span>
        <span class="lbl">Side Vector (Fx, Fy)</span><span class="val" id="hSide">0.0, 0.0 N</span>
        <span class="lbl">Side Force Magnitude</span><span class="val" id="hSideMag">0.0 N</span>
        <span class="lbl">Effective Gimbal Angle</span><span class="val hi" id="hGimbal">0.0°</span>
        <span class="lbl">Radial Sideways Spill</span><span class="val warn" id="hSpill">0%</span>
        <span class="lbl">Paddles (P1 / P2 / P3 / P4)</span><span class="val" id="hPad">0° / 0° / 0° / 0°</span>
        <span class="lbl">Servo Horns (S1–S4)</span><span class="val" id="hSrv">-13° / -13° / -13° / -13°</span>
      </div>
    </div>
    <div class="cam-bar">
      <button onclick="setCam(0.68,0.38,165)">Iso</button>
      <button onclick="setCam(0.0,0.08,118)">Side Close-Up</button>
      <button onclick="setCam(1.57,1.42,140)">Nozzle Top</button>
      <button onclick="setCam(-0.8,-0.15,155)">Under Hood</button>
    </div>
  </div>
  <div class="panel">
    <div class="sec">
      <h2><span>Virtual TVC Joystick</span><span class="mono" id="joyTxt">X:0% Y:0%</span></h2>
      <div class="joy-wrap">
        <div class="joy" id="joy">
          <div class="joy-ring"></div>
          <span class="joy-lbl" style="top:5px;left:50%;transform:translateX(-50%)">+Y</span>
          <span class="joy-lbl" style="bottom:5px;left:50%;transform:translateX(-50%)">-Y</span>
          <span class="joy-lbl" style="left:6px;top:50%;transform:translateY(-50%)">-X</span>
          <span class="joy-lbl" style="right:6px;top:50%;transform:translateY(-50%)">+X</span>
          <div class="knob" id="knob"></div>
        </div>
        <div class="row" style="width:100%;margin:2px 0 0;">
          <label class="chk"><input type="checkbox" id="chkSpring" checked /> Spring Center</label>
          <span style="font-size:10px;color:#7e91a8;">WASD / Arrows</span>
        </div>
      </div>
    </div>
    <div class="sec">
      <h2><span>Throttle Shutoff</span><span class="mono" id="thrTxt">0% (0.0°)</span></h2>
      <input type="range" id="rngThr" min="0" max="100" step="0.5" value="0" />
      <div class="row" style="margin:2px 0 0;font-size:10px;color:#7e91a8;"><span>0% Full Open</span><span>100% Closed (58°)</span></div>
    </div>
    <div class="sec">
      <h2><span>Presets & Layers</span></h2>
      <div class="btn-grid">
        <button onclick="preset(0,0,0)">0° Neutral</button>
        <button onclick="preset(1,0,0)">Steer +X (-20/+38°)</button>
        <button onclick="preset(0,0,50)">50% Throttle</button>
        <button onclick="preset(0,0,100)">58° Shutoff</button>
        <button onclick="presetWideOpen()">Wide Open (-20°)</button>
        <button id="btnHull" class="active" onclick="toggleOpt('hull')">Ø190 Hull</button>
        <button id="btnPlume" class="active" onclick="toggleOpt('plume')">Exhaust Plume</button>
        <button id="btnManual" onclick="toggleOpt('manual')">Manual P1–P4</button>
        <button id="btnPeak" onclick="toggleOpt('peak')">275N / 336N</button>
      </div>
    </div>
    <div class="sec" id="manualBox" style="display:none;">
      <h2><span>Manual Paddle Override</span><button style="padding:2px 6px;font-size:10px;" onclick="toggleOpt('manual')">Exit</button></h2>
      <div class="row"><span>P1 (+X)</span><span class="mono" id="mp1v">0°</span></div>
      <input type="range" id="mp1" min="-20" max="58" step="0.5" value="0" />
      <div class="row"><span>P2 (+Y)</span><span class="mono" id="mp2v">0°</span></div>
      <input type="range" id="mp2" min="-20" max="58" step="0.5" value="0" />
      <div class="row"><span>P3 (-X)</span><span class="mono" id="mp3v">0°</span></div>
      <input type="range" id="mp3" min="-20" max="58" step="0.5" value="0" />
      <div class="row"><span>P4 (-Y)</span><span class="mono" id="mp4v">0°</span></div>
      <input type="range" id="mp4" min="-20" max="58" step="0.5" value="0" />
    </div>
    <div class="sec">
      <h2><span>v3.3 Mechanism Specs</span></h2>
      <div class="mini-grid">
        <span>Hinge (X, Z)</span><span class="mono" style="text-align:right">25.5, +3.5 mm</span>
        <span>Pin (Closed)</span><span class="mono" style="text-align:right">41.0, +10.0 mm</span>
        <span>Travel</span><span class="mono" style="text-align:right">-20° .. +58°</span>
        <span>Rod Length</span><span class="mono" style="text-align:right">__RODLEN__ mm</span>
        <span>Horn Radius</span><span class="mono" style="text-align:right">12.0 mm</span>
        <span>Inner Dome Z</span><span class="mono" style="text-align:right">+17.0 mm</span>
      </div>
    </div>
  </div>
</div>
<script>
const P = __PARAMS__;
const RAW = __MESHES__;

function b64ToInt16(s){const b=atob(s),a=new Uint8Array(b.length);for(let i=0;i<b.length;i++)a[i]=b.charCodeAt(i);return new Int16Array(a.buffer);}
function b64ToInt8(s){const b=atob(s),a=new Uint8Array(b.length);for(let i=0;i<b.length;i++)a[i]=b.charCodeAt(i);return new Int8Array(a.buffer);}

const gl = document.getElementById('gl').getContext('webgl', {antialias:true, alpha:true});
const VS = `
attribute vec3 aPos;
attribute vec3 aNrm;
uniform mat4 uMVP;
uniform mat4 uModel;
varying vec3 vNrm;
varying vec3 vWPos;
void main(){
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWPos = wp.xyz;
  vNrm = mat3(uModel) * aNrm;
  gl_Position = uMVP * vec4(aPos, 1.0);
}`;
const FS = `
precision mediump float;
uniform vec4 uColor;
uniform vec3 uEye;
uniform float uUnlit;
varying vec3 vNrm;
varying vec3 vWPos;
void main(){
  if(uUnlit > 0.5){ gl_FragColor = uColor; return; }
  vec3 N = normalize(vNrm);
  if(!gl_FrontFacing) N = -N;
  vec3 V = normalize(uEye - vWPos);
  vec3 L1 = normalize(vec3(0.55, -0.45, 0.72));
  vec3 L2 = normalize(vec3(-0.6, 0.6, 0.25));
  float d1 = max(dot(N, L1), 0.0);
  float d2 = max(dot(N, L2), 0.0) * 0.45;
  float hemi = 0.24 + 0.14 * clamp(N.z, -1.0, 1.0);
  vec3 H = normalize(L1 + V);
  float spec = pow(max(dot(N, H), 0.0), 34.0) * 0.35;
  vec3 col = uColor.rgb * (hemi + d1 * 0.85 + d2) + vec3(spec);
  gl_FragColor = vec4(col, uColor.a);
}`;
function mkShader(t, src){const s=gl.createShader(t);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(s));return s;}
const prog = gl.createProgram();
gl.attachShader(prog, mkShader(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, mkShader(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
gl.useProgram(prog);

const aPos = gl.getAttribLocation(prog, 'aPos');
const aNrm = gl.getAttribLocation(prog, 'aNrm');
const uMVP = gl.getUniformLocation(prog, 'uMVP');
const uModel = gl.getUniformLocation(prog, 'uModel');
const uColor = gl.getUniformLocation(prog, 'uColor');
const uEye = gl.getUniformLocation(prog, 'uEye');
const uUnlit = gl.getUniformLocation(prog, 'uUnlit');

function uploadMesh(m){
  const pi = b64ToInt16(m.p), ni = b64ToInt8(m.nr);
  const pf = new Float32Array(pi.length), nf = new Float32Array(ni.length);
  for(let i=0;i<pi.length;i++) pf[i] = pi[i] * 0.01;
  for(let i=0;i<ni.length;i++) nf[i] = ni[i] / 127.0;
  const pb = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, pb); gl.bufferData(gl.ARRAY_BUFFER, pf, gl.STATIC_DRAW);
  const nb = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, nb); gl.bufferData(gl.ARRAY_BUFFER, nf, gl.STATIC_DRAW);
  return {pb, nb, count: m.n};
}
const M = {};
for(const k in RAW) M[k] = uploadMesh(RAW[k]);

// Simple procedural cone & cylinder for exhaust plume and force arrow
function makeCone(r0, r1, len, segs){
  const pos=[], nrm=[];
  for(let i=0;i<segs;i++){
    const a0=2*Math.PI*i/segs, a1=2*Math.PI*(i+1)/segs;
    const c0=Math.cos(a0), s0=Math.sin(a0), c1=Math.cos(a1), s1=Math.sin(a1);
    const p0=[r0*c0,r0*s0,0], p1=[r0*c1,r0*s1,0], p2=[r1*c1,r1*s1,len], p3=[r1*c0,r1*s0,len];
    pos.push(...p0,...p1,...p2, ...p0,...p2,...p3);
    for(let k=0;k<6;k++) nrm.push(0,0,1);
  }
  const pb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,pb);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(pos),gl.STATIC_DRAW);
  const nb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,nb);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(nrm),gl.STATIC_DRAW);
  return {pb,nb,count:pos.length/3};
}
const M_PLUME = makeCone(9.2, 16.5, 1.0, 24);
const M_SPILL = makeCone(3.0, 12.5, 1.0, 18);
const M_SHAFT = makeCone(1.8, 1.8, 1.0, 12);
const M_HEAD  = makeCone(4.4, 0.0, 1.0, 14);

function m4Id(){return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]);}
function m4Mul(a,b){const o=new Float32Array(16);for(let c=0;c<4;c++)for(let r=0;r<4;r++)o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];return o;}
function m4T(x,y,z){return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1]);}
function m4S(x,y,z){return new Float32Array([x,0,0,0, 0,y,0,0, 0,0,z,0, 0,0,0,1]);}
function m4Rx(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([1,0,0,0, 0,c,s,0, 0,-s,c,0, 0,0,0,1]);}
function m4Ry(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,0,-s,0, 0,1,0,0, s,0,c,0, 0,0,0,1]);}
function m4Rz(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,s,0,0, -s,c,0,0, 0,0,1,0, 0,0,0,1]);}
function m4Persp(fov,asp,n,f){const t=1/Math.tan(fov/2),d=1/(n-f);return new Float32Array([t/asp,0,0,0, 0,t,0,0, 0,0,(f+n)*d,-1, 0,0,2*f*n*d,0]);}
function m4Look(e,tg,u){
  let zx=e[0]-tg[0],zy=e[1]-tg[1],zz=e[2]-tg[2],zl=Math.hypot(zx,zy,zz);zx/=zl;zy/=zl;zz/=zl;
  let xx=u[1]*zz-u[2]*zy,xy=u[2]*zx-u[0]*zz,xz=u[0]*zy-u[1]*zx,xl=Math.hypot(xx,xy,xz);xx/=xl;xy/=xl;xz/=xl;
  let yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
  return new Float32Array([xx,yx,zx,0, xy,yy,zy,0, xz,yz,zz,0, -(xx*e[0]+xy*e[1]+xz*e[2]),-(yx*e[0]+yy*e[1]+yz*e[2]),-(zx*e[0]+zy*e[1]+zz*e[2]),1]);
}
function m4AlignZ(dx,dy,dz){
  const l=Math.hypot(dx,dy,dz)||1;dx/=l;dy/=l;dz/=l;
  const az=Math.atan2(dy,dx);
  const el=Math.acos(Math.max(-1,Math.min(1,dz)));
  return m4Mul(m4Rz(az), m4Ry(el));
}

function solveIK(thetaDeg){
  const a = -thetaDeg * Math.PI / 180;
  const c = Math.cos(a), s = Math.sin(a);
  const px = P.hingeX + P.pinDX * c + P.pinDZ * s;
  const pz = P.hingeZ - P.pinDX * s + P.pinDZ * c;
  const dx = px - P.servoX, dz = pz - P.servoZ;
  const d = Math.hypot(dx, dz);
  let v = (P.hornR*P.hornR + d*d - P.rodLen*P.rodLen) / (2 * P.hornR * d);
  v = Math.max(-1, Math.min(1, v));
  const ang = Math.atan2(dz, dx) - Math.acos(v);
  const hx = P.servoX + P.hornR * Math.cos(ang);
  const hz = P.servoZ + P.hornR * Math.sin(ang);
  return {px, pz, hx, hz, hornAng: ang, rodAng: Math.atan2(pz - hz, px - hx)};
}

function interpSweep(arr, deg){
  const d = Math.max(0, Math.min(58, deg));
  for(let i=0;i<arr.length-1;i++){
    const a=arr[i], b=arr[i+1];
    if(d>=a.paddle_deg && d<=b.paddle_deg){
      const t=(d-a.paddle_deg)/(b.paddle_deg-a.paddle_deg);
      return {
        fSide: a.f_side_n + (b.f_side_n - a.f_side_n)*t,
        axPct: a.axial_pct + (b.axial_pct - a.axial_pct)*t,
        jetPct: a.jet_intercepted_pct + (b.jet_intercepted_pct - a.jet_intercepted_pct)*t
      };
    }
  }
  const l = arr[arr.length-1];
  return {fSide:l.f_side_n, axPct:l.axial_pct, jetPct:l.jet_intercepted_pct};
}

const opt = {hull:true, plume:true, manual:false, peak:false};
let joyX = 0, joyY = 0, throttle = 0, spring = true;
let paddles = [0,0,0,0];
let camYaw = 0.68, camPitch = 0.38, camDist = 165, tgtZ = -18;
let drag = null;

function setCam(y,p,d){ camYaw=y; camPitch=p; camDist=d; }
function toggleOpt(k){
  opt[k] = !opt[k];
  if(k==='hull') document.getElementById('btnHull').classList.toggle('active', opt.hull);
  if(k==='plume') document.getElementById('btnPlume').classList.toggle('active', opt.plume);
  if(k==='manual'){
    document.getElementById('btnManual').classList.toggle('active', opt.manual);
    document.getElementById('manualBox').style.display = opt.manual ? 'block' : 'none';
    document.getElementById('modeBadge').textContent = opt.manual ? 'MANUAL P1–P4 OVERRIDE' : 'JOYSTICK TVC + THROTTLE';
  }
  if(k==='peak') document.getElementById('btnPeak').textContent = opt.peak ? '336N Peak' : '275N / 336N';
}
function preset(jx, jy, thr){
  opt.manual = false;
  document.getElementById('btnManual').classList.remove('active');
  document.getElementById('manualBox').style.display = 'none';
  document.getElementById('modeBadge').textContent = 'JOYSTICK TVC + THROTTLE';
  joyX = jx; joyY = jy; throttle = thr;
  document.getElementById('rngThr').value = thr;
  updateJoyKnob();
}
function presetWideOpen(){
  opt.manual = true;
  document.getElementById('btnManual').classList.add('active');
  document.getElementById('manualBox').style.display = 'block';
  document.getElementById('modeBadge').textContent = 'WIDE OPEN (-20°)';
  paddles = [-20, -20, -20, -20];
  ['mp1','mp2','mp3','mp4'].forEach((id,i)=>{
    document.getElementById(id).value = -20;
    document.getElementById(id+'v').textContent = '-20.0°';
  });
}

const joyEl = document.getElementById('joy'), knobEl = document.getElementById('knob');
let joyDrag = false;
function updateJoyKnob(){
  knobEl.style.left = (50 + joyX * 38) + '%';
  knobEl.style.top  = (50 - joyY * 38) + '%';
  document.getElementById('joyTxt').textContent = `X:${Math.round(joyX*100)}% Y:${Math.round(joyY*100)}%`;
}
function joyFromEvt(e){
  const r = joyEl.getBoundingClientRect();
  const cx = (e.touches ? e.touches[0].clientX : e.clientX) - (r.left + r.width/2);
  const cy = (e.touches ? e.touches[0].clientY : e.clientY) - (r.top + r.height/2);
  const maxR = r.width * 0.39;
  let nx = cx / maxR, ny = -cy / maxR;
  const mag = Math.hypot(nx, ny);
  if(mag > 1){ nx /= mag; ny /= mag; }
  joyX = nx; joyY = ny; updateJoyKnob();
}
joyEl.addEventListener('pointerdown', e => { joyDrag=true; joyEl.setPointerCapture(e.pointerId); joyFromEvt(e); });
joyEl.addEventListener('pointermove', e => { if(joyDrag) joyFromEvt(e); });
joyEl.addEventListener('pointerup', () => { joyDrag=false; if(spring){ joyX=0; joyY=0; updateJoyKnob(); } });
document.getElementById('chkSpring').addEventListener('change', e => { spring = e.target.checked; if(spring && !joyDrag){ joyX=0; joyY=0; updateJoyKnob(); }});
document.getElementById('rngThr').addEventListener('input', e => { throttle = parseFloat(e.target.value); });
['mp1','mp2','mp3','mp4'].forEach((id,i)=>{
  document.getElementById(id).addEventListener('input', e => {
    paddles[i] = parseFloat(e.target.value);
    document.getElementById(id+'v').textContent = paddles[i].toFixed(1)+'°';
  });
});

const keys = {};
window.addEventListener('keydown', e => keys[e.key.toLowerCase()] = true);
window.addEventListener('keyup', e => keys[e.key.toLowerCase()] = false);

const canvas = document.getElementById('gl');
canvas.addEventListener('pointerdown', e => { drag = {x:e.clientX, y:e.clientY, yaw:camYaw, pitch:camPitch}; canvas.setPointerCapture(e.pointerId); });
canvas.addEventListener('pointermove', e => {
  if(!drag) return;
  camYaw = drag.yaw - (e.clientX - drag.x) * 0.008;
  camPitch = Math.max(-1.45, Math.min(1.48, drag.pitch + (e.clientY - drag.y) * 0.008));
});
canvas.addEventListener('pointerup', () => drag = null);
canvas.addEventListener('wheel', e => { e.preventDefault(); camDist = Math.max(55, Math.min(340, camDist + e.deltaY * 0.14)); }, {passive:false});

function drawMesh(m, model, vp, color, unlit=false){
  gl.bindBuffer(gl.ARRAY_BUFFER, m.pb);
  gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 0, 0);
  gl.enableVertexAttribArray(aPos);
  gl.bindBuffer(gl.ARRAY_BUFFER, m.nb);
  gl.vertexAttribPointer(aNrm, 3, gl.FLOAT, false, 0, 0);
  gl.enableVertexAttribArray(aNrm);
  gl.uniformMatrix4fv(uModel, false, model);
  gl.uniformMatrix4fv(uMVP, false, m4Mul(vp, model));
  gl.uniform4fv(uColor, color);
  gl.uniform1f(uUnlit, unlit ? 1.0 : 0.0);
  gl.drawArrays(gl.TRIANGLES, 0, m.count);
}

function resize(){
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if(canvas.width !== Math.round(w*dpr) || canvas.height !== Math.round(h*dpr)){
    canvas.width = Math.round(w*dpr); canvas.height = Math.round(h*dpr);
  }
  gl.viewport(0, 0, canvas.width, canvas.height);
}

function frame(ts){
  resize();
  if(!joyDrag && !opt.manual){
    let kx = (keys['d']||keys['arrowright']?1:0) - (keys['a']||keys['arrowleft']?1:0);
    let ky = (keys['w']||keys['arrowup']?1:0) - (keys['s']||keys['arrowdown']?1:0);
    if(kx||ky){
      const l=Math.hypot(kx,ky); joyX=kx/l; joyY=ky/l; updateJoyKnob();
    } else if(spring && (Math.abs(joyX)>0.001 || Math.abs(joyY)>0.001)){
      joyX*=0.82; joyY*=0.82; if(Math.abs(joyX)<0.005)joyX=0; if(Math.abs(joyY)<0.005)joyY=0; updateJoyKnob();
    }
  }
  const baseDeg = (throttle / 100.0) * 58.0;
  document.getElementById('thrTxt').textContent = `${throttle.toFixed(0)}% (${baseDeg.toFixed(1)}°)`;
  if(!opt.manual){
    // Differential TVC mixer with active wide-open (-20 deg) clearance on the opposite paddle:
    // Pushing stick +X closes -X paddle (P3) AND pulls +X paddle (P1) open to make way for exhaust
    const tx = joyX * 38.0, ty = joyY * 38.0;
    paddles[0] = Math.max(-20, Math.min(58, baseDeg - tx)); // +X
    paddles[1] = Math.max(-20, Math.min(58, baseDeg - ty)); // +Y
    paddles[2] = Math.max(-20, Math.min(58, baseDeg + tx)); // -X
    paddles[3] = Math.max(-20, Math.min(58, baseDeg + ty)); // -Y
  }

  // Compute live physics forces from real sweep data
  const sw = opt.peak ? P.sweepPeak : P.sweepAvg;
  const fBase = opt.peak ? 336.4 : 275.0;
  const s = paddles.map(d => interpSweep(sw, d));
  const fX = s[2].fSide - s[0].fSide;
  const fY = s[3].fSide - s[1].fSide;
  const fSideMag = Math.hypot(fX, fY);
  const axPct = (s[0].axPct + s[1].axPct + s[2].axPct + s[3].axPct) * 0.25;
  const fZ = fBase * (axPct / 100.0);
  const spillPct = Math.min(100, (s[0].jetPct + s[1].jetPct + s[2].jetPct + s[3].jetPct) * 0.25);
  const gimbalDeg = Math.atan2(fSideMag, Math.max(0.01, fZ)) * 180 / Math.PI;

  const eye = [camDist*Math.cos(camPitch)*Math.cos(camYaw), camDist*Math.cos(camPitch)*Math.sin(camYaw), tgtZ + camDist*Math.sin(camPitch)];
  const vp = m4Mul(m4Persp(0.68, canvas.width / Math.max(1,canvas.height), 1.0, 900.0), m4Look(eye, [0,0,tgtZ], [0,0,1]));

  gl.clearColor(0,0,0,0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.disable(gl.BLEND);
  gl.uniform3fv(uEye, eye);

  // Static structure
  drawMesh(M.motor,  m4Id(), vp, [0.22,0.25,0.30,1]);
  drawMesh(M.nozzle, m4Id(), vp, [0.30,0.31,0.35,1]);
  drawMesh(M.crown,  m4Id(), vp, [0.74,0.78,0.82,1]);
  drawMesh(M.saddle, m4Id(), vp, [0.80,0.62,0.24,1]);

  // 4x articulated quadrants with exact live 4-bar IK
  const hornAngles = [];
  for(let i=0;i<4;i++){
    const az = i * Math.PI * 0.5;
    const Rz = m4Rz(az);
    const th = paddles[i];
    const ik = solveIK(th);
    hornAngles.push(Math.round(ik.hornAng * 180 / Math.PI));

    drawMesh(M.servo, Rz, vp, [0.12,0.38,0.72,1]);
    drawMesh(M.horn,  m4Mul(Rz, m4Mul(m4T(P.servoX, 0, P.servoZ), m4Ry(-ik.hornAng))), vp, [0.84,0.20,0.20,1]);
    drawMesh(M.rod,   m4Mul(Rz, m4Mul(m4T(ik.hx, 0, ik.hz), m4Ry(-ik.rodAng))), vp, [0.84,0.87,0.90,1]);
    drawMesh(M.paddle, m4Mul(Rz, m4Mul(m4T(P.hingeX, 0, P.hingeZ), m4Ry(-th * Math.PI / 180))), vp, [0.34,0.37,0.42,1]);
    drawMesh(M.pin_hinge,  m4Mul(Rz, m4T(P.hingeX, 0, P.hingeZ)), vp, [0.62,0.66,0.72,1]);
    drawMesh(M.pin_paddle, m4Mul(Rz, m4T(ik.px, 0, ik.pz)), vp, [0.62,0.66,0.72,1]);
    drawMesh(M.pin_servo,  m4Mul(Rz, m4T(ik.hx, 0, ik.hz)), vp, [0.62,0.66,0.72,1]);
  }

  // Translucent cutaway hull
  if(opt.hull){
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    drawMesh(M.hull, m4Id(), vp, [0.76,0.82,0.88,0.24]);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }

  // Live glowing exhaust plume + 4 sideways radial spill jets + thrust vector arrow
  if(opt.plume){
    const pulse = 0.94 + 0.08 * Math.sin(ts * 0.045);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
    gl.depthMask(false);

    if(axPct > 1.5){
      const plumeLen = (26.0 + 78.0 * (axPct / 100.0)) * pulse;
      const gDirX = fX / fBase, gDirY = fY / fBase, gDirZ = Math.max(0.12, fZ / fBase);
      const Pm = m4Mul(m4T(0, 0, 0.5), m4Mul(m4AlignZ(gDirX, gDirY, gDirZ), m4S(1, 1, plumeLen)));
      drawMesh(M_PLUME, Pm, vp, [1.0, 0.56, 0.14, 0.42 * Math.min(1, axPct/60)], true);
      const PmCore = m4Mul(m4T(0, 0, 0.5), m4Mul(m4AlignZ(gDirX, gDirY, gDirZ), m4S(0.55, 0.55, plumeLen * 0.72)));
      drawMesh(M_PLUME, PmCore, vp, [1.0, 0.92, 0.55, 0.65 * Math.min(1, axPct/60)], true);
    }

    // 4 sideways radial spill plumes shooting out at Z = +8.5 mm beneath the concave dome
    for(let i=0;i<4;i++){
      const jp = s[i].jetPct / 100.0;
      if(jp > 0.02){
        const az = i * Math.PI * 0.5;
        const slen = (14.0 + 48.0 * jp) * pulse;
        const Sm = m4Mul(m4Rz(az), m4Mul(m4T(8.0, 0, 8.8), m4Mul(m4Ry(Math.PI/2), m4S(0.85, 0.85, slen))));
        drawMesh(M_SPILL, Sm, vp, [1.0, 0.48, 0.10, Math.min(0.62, 0.18 + 0.55 * jp)], true);
      }
    }
    gl.depthMask(true);
    gl.disable(gl.BLEND);

    // Bright green thrust steering vector arrow
    const vLen = Math.hypot(fX, fY, fZ) / fBase * 70.0;
    if(vLen > 4.0){
      const Am = m4Mul(m4T(0, 0, 12.0), m4AlignZ(fX, fY, fZ));
      drawMesh(M_SHAFT, m4Mul(Am, m4S(1, 1, vLen)), vp, [0.24, 0.94, 0.56, 1], true);
      drawMesh(M_HEAD,  m4Mul(Am, m4Mul(m4T(0, 0, vLen), m4S(1, 1, 12.0))), vp, [0.35, 1.0, 0.66, 1], true);
    }
  }

  // Update HUD
  document.getElementById('hAxial').textContent = `${fZ.toFixed(1)} N (${axPct.toFixed(1)}%)`;
  document.getElementById('hSide').textContent = `${fX.toFixed(1)}, ${fY.toFixed(1)} N`;
  document.getElementById('hSideMag').textContent = `${fSideMag.toFixed(1)} N`;
  document.getElementById('hGimbal').textContent = `${gimbalDeg.toFixed(1)}°`;
  document.getElementById('hSpill').textContent = `${spillPct.toFixed(0)}%`;
  document.getElementById('hPad').textContent = paddles.map(v=>v.toFixed(0)+'°').join(' / ');
  document.getElementById('hSrv').textContent = hornAngles.map(v=>v+'°').join(' / ');

  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
</script>
</body>
</html>
"""

html = (
    html.replace("__PARAMS__", json.dumps(params))
        .replace("__MESHES__", json.dumps(meshes))
        .replace("__RODLEN__", str(ROD_LEN))
)

with open(OUT_HTML, "w", encoding="utf-8") as f:
    f.write(html)

size_kb = os.path.getsize(OUT_HTML) / 1024.0
print(json.dumps({
    "html_path": OUT_HTML,
    "size_kb": round(size_kb, 1),
    "rod_len_mm": ROD_LEN,
    "mesh_counts": {k: v["n"] // 3 for k, v in meshes.items()},
    "external_urls": ("http://" in html) or ("https://" in html),
}))
part = v33.build_paddle_local()
