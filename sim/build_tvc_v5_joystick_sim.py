import base64
import json
import math
import os
import sys
import numpy as np
from build123d import *

ROOT = r"c:\Cherry's projects\Solid Motor VTOL Rocket"
OUT_HTML = os.path.join(ROOT, "media", "tvc_v5_joystick_sim.html")
os.makedirs(os.path.dirname(OUT_HTML), exist_ok=True)

if os.path.join(ROOT, "sim") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "sim"))

import build_tvc_v5_cad as v5

with open(os.path.join(ROOT, "data", "tvc_paddle_analysis.json"), "r", encoding="utf-8") as f:
    analysis = json.load(f)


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


def shape_to_b64_mesh(shape, tol=0.14):
    verts, tris = shape.tessellate(tol)
    v = np.array([[pt.X, pt.Y, pt.Z] for pt in verts], dtype=np.float32)
    t = np.array(tris, dtype=np.int32)
    p0_v, p1_v, p2_v = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    fn = np.cross(p1_v - p0_v, p2_v - p0_v)
    lens = np.linalg.norm(fn, axis=1, keepdims=True)
    lens[lens < 1e-9] = 1.0
    fn = fn / lens
    pos = v[t.reshape(-1)]
    nrm = np.repeat(fn, 3, axis=0)
    pos_i16 = np.clip(np.round(pos * 100.0), -32767, 32767).astype(np.int16)
    nrm_i8 = np.clip(np.round(nrm * 127.0), -127, 127).astype(np.int8)
    return {
        "n": int(len(pos_i16)),
        "p": base64.b64encode(pos_i16.tobytes()).decode("ascii"),
        "nr": base64.b64encode(nrm_i8.tobytes()).decode("ascii"),
    }


crown_px = v5.build_hinge_crown_half()
saddle_px = v5.build_servo_saddle_half()

meshes = {
    "motor": shape_to_b64_mesh(v5.build_motor_aft(), tol=0.18),
    "nozzle": shape_to_b64_mesh(v5.build_nozzle(), tol=0.14),
    "hull": shape_to_b64_mesh(v5.build_hull_section(), tol=0.25),
    "crown_half": shape_to_b64_mesh(crown_px, tol=0.15),
    "saddle_half": shape_to_b64_mesh(saddle_px, tol=0.18),
    "servo_t": shape_to_b64_mesh(v5.build_servo_box(
        v5.SERVO_T_X_MIN, v5.SERVO_T_THICK_X, -45.0, v5.SERVO_T_H_Y,
        v5.SERVO_T_Z_TOP, v5.SERVO_T_LEN_Z, v5.SERVO_T_SHAFT_X, v5.SERVO_T_SHAFT_Z,
        v5.COL_SERVO_T, "st", 0.0,
    ), tol=0.18),
    "servo_c": shape_to_b64_mesh(v5.build_servo_box(
        v5.SERVO_C_U_MIN, v5.SERVO_C_THICK_U, -32.5, v5.SERVO_C_H_V,
        v5.SERVO_C_Z_TOP, v5.SERVO_C_LEN_Z, v5.SERVO_C_SHAFT_U, v5.SERVO_C_SHAFT_Z,
        v5.COL_SERVO_C, "sc", 0.0,
    ), tol=0.18),
    "paddle_t": shape_to_b64_mesh(v5.build_throttle_paddle_local(), tol=0.12),
    "paddle_c": shape_to_b64_mesh(v5.build_corner_paddle_local(), tol=0.14),
    "horn_t": shape_to_b64_mesh(build_local_bar(v5.HORN_T_R, 8.0, 3.2, v5.LINK_PIN_R, -4.0), tol=0.12),
    "rod_t": shape_to_b64_mesh(build_local_bar(v5.ROD_T_LEN, 6.5, v5.ROD_T_THICK, v5.LINK_PIN_R, 0.0), tol=0.12),
    "horn_c": shape_to_b64_mesh(build_local_bar(v5.HORN_C_R, 7.4, 2.8, v5.LINK_PIN_R, -3.5), tol=0.12),
    "rod_c": shape_to_b64_mesh(build_local_bar(v5.ROD_C_LEN, 5.6, v5.ROD_C_THICK, v5.LINK_PIN_R, 0.0), tol=0.12),
    "pin_ht": shape_to_b64_mesh(build_local_pin(v5.HINGE_PIN_R, 16.4, 0.0), tol=0.12),
    "pin_pt": shape_to_b64_mesh(build_local_pin(v5.LINK_PIN_R, 16.0, 0.0), tol=0.12),
    "pin_st": shape_to_b64_mesh(build_local_pin(v5.LINK_PIN_R, 9.0, -1.7), tol=0.12),
    "pin_hc": shape_to_b64_mesh(build_local_pin(v5.HINGE_PIN_R, 15.5, 0.0), tol=0.12),
    "pin_pc": shape_to_b64_mesh(build_local_pin(v5.LINK_PIN_R, 11.2, 0.0), tol=0.12),
    "pin_sc": shape_to_b64_mesh(build_local_pin(v5.LINK_PIN_R, 8.6, -1.7), tol=0.12),
}

params = {
    "T": {
        "hx": v5.HINGE_T_X, "hz": v5.HINGE_T_Z,
        "pdx": round(v5.PIN_T_DX, 6), "pdz": round(v5.PIN_T_DZ, 6),
        "sx": v5.SERVO_T_SHAFT_X, "sz": v5.SERVO_T_SHAFT_Z,
        "hornR": v5.HORN_T_R, "rodLen": v5.ROD_T_LEN,
        "openDeg": v5.THROTTLE_OPEN_DEG, "closeDeg": v5.THROTTLE_CLOSE_DEG,
    },
    "C": {
        "hx": v5.HINGE_C_U, "hz": v5.HINGE_C_Z,
        "pdx": round(v5.PIN_C_DX, 6), "pdz": round(v5.PIN_C_DZ, 6),
        "sx": v5.SERVO_C_SHAFT_U, "sz": v5.SERVO_C_SHAFT_Z,
        "hornR": v5.HORN_C_R, "rodLen": v5.ROD_C_LEN,
        "foldDeg": v5.CORNER_FOLD_DEG, "activeDeg": v5.CORNER_ACTIVE_DEG,
    },
    "sweepAvg": analysis["tvc_sweep_avg_275N"],
    "sweepPeak": analysis["tvc_sweep_peak_336N"],
}

html = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>M2 TVC v5 Beta — 6-Paddle Prototyping Architecture (2 Blunt Throttle + 4 Wide TVC)</title>
<style>
  * { box-sizing: border-box; user-select: none; }
  html, body { margin:0; height:100%; background:#0a0f16; color:#e6edf3; font-family:system-ui,-apple-system,Segoe UI,sans-serif; overflow:hidden; }
  .app { display:grid; grid-template-columns: 1fr 336px; height:100vh; }
  .view { position:relative; overflow:hidden; background:radial-gradient(circle at 50% 42%, #182332 0%, #090d14 78%); }
  canvas { width:100%; height:100%; display:block; cursor:grab; }
  canvas:active { cursor:grabbing; }
  .topbar { position:absolute; top:12px; left:14px; right:14px; display:flex; justify-content:space-between; align-items:center; pointer-events:none; gap:10px; }
  .title-card { background:#101722cc; border:1px solid #283546; border-radius:10px; padding:8px 13px; backdrop-filter:blur(6px); }
  .title-card h1 { margin:0; font-size:14px; font-weight:700; }
  .title-card p { margin:2px 0 0; font-size:11px; color:#91a0b3; }
  .badge { background:#d2992226; border:1px solid #e3b34166; color:#f2cc60; font-size:11px; font-weight:700; padding:4px 10px; border-radius:99px; }
  .badge.safe { background:#23863626; border-color:#3fb95066; color:#58e6a0; }
  .hud { position:absolute; left:14px; bottom:14px; background:#0e1520d9; border:1px solid #283546; border-radius:10px; padding:10px 13px; min-width:290px; font-size:11.2px; pointer-events:none; }
  .hud .grid { display:grid; grid-template-columns:1fr auto; gap:3px 14px; }
  .hud .lbl { color:#8b9bb0; }
  .hud .val { font-variant-numeric:tabular-nums; font-weight:600; text-align:right; }
  .hud .val.hi { color:#58e6a0; }
  .hud .val.warn { color:#ffb85c; }
  .hud .val.teal { color:#4fd1c5; }
  .cam-bar { position:absolute; right:14px; bottom:14px; display:flex; gap:6px; }
  .panel { background:#111822; border-left:1px solid #243040; padding:12px 13px; display:flex; flex-direction:column; gap:10px; overflow-y:auto; }
  .sec { background:#161f2c; border:1px solid #253244; border-radius:10px; padding:9px 11px; }
  .sec h2 { margin:0 0 7px; font-size:10.5px; text-transform:uppercase; letter-spacing:0.7px; color:#8b9bb0; display:flex; justify-content:space-between; align-items:center; }
  .joy-wrap { display:flex; flex-direction:column; align-items:center; gap:5px; }
  .joy { width:180px; height:180px; border-radius:50%; background:radial-gradient(circle,#1e2a3b 0%,#0f1620 75%); border:2px solid #304259; position:relative; touch-action:none; cursor:crosshair; }
  .joy::before, .joy::after { content:''; position:absolute; background:#2c3d52; pointer-events:none; }
  .joy::before { left:50%; top:10px; bottom:10px; width:1px; transform:translateX(-50%); }
  .joy::after { top:50%; left:10px; right:10px; height:1px; transform:translateY(-50%); }
  .joy-ring { position:absolute; left:50%; top:50%; width:90px; height:90px; border-radius:50%; border:1px dashed #3a506b; transform:translate(-50%,-50%); pointer-events:none; }
  .joy-lbl { position:absolute; font-size:9px; color:#6d8099; pointer-events:none; font-weight:700; }
  .knob { position:absolute; width:36px; height:36px; border-radius:50%; left:50%; top:50%; transform:translate(-50%,-50%); background:radial-gradient(circle at 35% 30%, #f7b973, #d97706 72%); border:2px solid #ffe4c2; box-shadow:0 4px 16px #0008, 0 0 12px #d9770666; pointer-events:none; }
  .row { display:flex; align-items:center; justify-content:space-between; gap:8px; font-size:11px; margin:3px 0; }
  input[type=range] { width:100%; accent-color:#3fb950; cursor:pointer; }
  input[type=range].corner { accent-color:#f59e0b; }
  .btn-grid { display:grid; grid-template-columns:1fr 1fr; gap:5px; }
  button { background:#1d2838; color:#dce6f2; border:1px solid #314257; border-radius:7px; padding:5px 7px; font-size:10.8px; font-weight:600; cursor:pointer; transition:0.12s; }
  button:hover { background:#273549; border-color:#4c6687; }
  button.active { background:#1f6feb33; border-color:#58a6ff; color:#9cd0ff; }
  label.chk { display:flex; align-items:center; gap:6px; font-size:11px; color:#c2cfdf; cursor:pointer; }
  .mono { font-variant-numeric:tabular-nums; }
</style>
</head>
<body>
<div class="app">
  <div class="view">
    <canvas id="gl"></canvas>
    <div class="topbar">
      <div class="title-card">
        <h1>M2 6-Paddle TVC v5 Beta — Prototyping Simulator</h1>
        <p>2× Blunt Throttle Clamshell (0°/180°, -20..+58°) + 4× Wide Supersonic TVC (45°–315°, -90..+38°) · 6-Servo Live IK</p>
      </div>
      <div class="badge safe" id="interlockBadge">TVC ACTIVE · JAWS PARKED -20°</div>
    </div>
    <div class="hud">
      <div class="grid">
        <span class="lbl">Axial Thrust</span><span class="val hi" id="hAxial">275.0 N (100%)</span>
        <span class="lbl">Side Vector (Fx, Fy)</span><span class="val" id="hSide">0.0, 0.0 N</span>
        <span class="lbl">Effective Gimbal Angle</span><span class="val hi" id="hGimbal">0.0°</span>
        <span class="lbl">Throttle Jaws (T1 +X / T2 -X)</span><span class="val" id="hT">-20° / -20°</span>
        <span class="lbl">Wide TVC Paddles (C1–C4)</span><span class="val teal" id="hC">-90° / -90° / -90° / -90°</span>
        <span class="lbl">Clamshell Shutoff</span><span class="val warn" id="hSpill">0% (Parked Open)</span>
      </div>
    </div>
    <div class="cam-bar">
      <button onclick="setCam(0.68,0.40,195)">Iso</button>
      <button onclick="setCam(0.785,1.42,165)">Top View</button>
      <button onclick="setCam(1.57,0.12,155)">Open ±Y Bay</button>
      <button onclick="setCam(0.0,0.08,145)">Jaw Side</button>
    </div>
  </div>
  <div class="panel">
    <div class="sec">
      <h2><span>4-Diagonal TVC Joystick</span><span class="mono" id="joyTxt">X:0% Y:0%</span></h2>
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
      <h2><span>2-Jaw Blunt Throttle (Option B)</span><span class="mono" id="thrTxt">0%</span></h2>
      <input type="range" id="rngThr" min="0" max="100" step="0.5" value="0" />
    </div>
    <div class="sec">
      <h2><span>Presets & Display</span></h2>
      <div class="btn-grid">
        <button onclick="preset(0,0,0)">Neutral (Open)</button>
        <button onclick="preset(0.71,0.71,0)">Diagonal +45°</button>
        <button onclick="preset(1,0,0)">Dual-Diag +X</button>
        <button onclick="preset(0,1,0)">Dual-Diag +Y</button>
        <button onclick="preset(0,0,50)">50% Throttle</button>
        <button onclick="preset(0,0,100)">58° Shutoff</button>
        <button id="btnHull" class="active" onclick="toggleOpt('hull')">Ø190 Hull</button>
        <button id="btnPlume" class="active" onclick="toggleOpt('plume')">Exhaust Plume</button>
        <button id="btnManual" onclick="toggleOpt('manual')">Manual 6-Ch</button>
      </div>
    </div>
    <div class="sec" id="manualBox" style="display:none;">
      <h2><span>Manual 6-Channel Override</span><button style="padding:1px 6px;font-size:9.5px;" onclick="toggleOpt('manual')">Exit</button></h2>
      <div class="row"><span>T1 (+X, 0°)</span><span class="mono" id="mt1v">-20°</span></div><input type="range" id="mt1" min="-20" max="58" step="0.5" value="-20" />
      <div class="row"><span>T2 (-X, 180°)</span><span class="mono" id="mt2v">-20°</span></div><input type="range" id="mt2" min="-20" max="58" step="0.5" value="-20" />
      <div class="row"><span>C1 (45°)</span><span class="mono" id="mc1v">-90°</span></div><input class="corner" type="range" id="mc1" min="-90" max="38" step="0.5" value="-90" />
      <div class="row"><span>C2 (135°)</span><span class="mono" id="mc2v">-90°</span></div><input class="corner" type="range" id="mc2" min="-90" max="38" step="0.5" value="-90" />
      <div class="row"><span>C3 (225°)</span><span class="mono" id="mc3v">-90°</span></div><input class="corner" type="range" id="mc3" min="-90" max="38" step="0.5" value="-90" />
      <div class="row"><span>C4 (315°)</span><span class="mono" id="mc4v">-90°</span></div><input class="corner" type="range" id="mc4" min="-90" max="38" step="0.5" value="-90" />
    </div>
    <div class="sec">
      <h2><span>v5 Beta Architecture (Option B)</span></h2>
      <div style="font-size:10.5px;color:#9eb0c6;line-height:1.45;">
        • <b>TVC Mode (Throttle ≤ 5%):</b> Both blunt jaws park wide open at <b>-20°</b>; 4 wide 22.5 mm supersonic diagonal paddles handle 360° steering (single paddle for diagonals, paired V-scoop for ±X / ±Y).<br/>
        • <b>Throttle Mode (&gt;5%):</b> Option B interlock folds all 4 TVC paddles flat to <b>-90°</b> below Z=0 before the 2 blunt jaws clamp to <b>+58°</b>, venting symmetrically out the open ±Y bays.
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
const VS = `attribute vec3 aPos; attribute vec3 aNrm; uniform mat4 uMVP, uModel; varying vec3 vNrm, vWPos;
void main(){ vec4 wp = uModel * vec4(aPos,1.0); vWPos=wp.xyz; vNrm=mat3(uModel)*aNrm; gl_Position=uMVP*vec4(aPos,1.0); }`;
const FS = `precision mediump float; uniform vec4 uColor; uniform vec3 uEye; uniform float uUnlit; varying vec3 vNrm, vWPos;
void main(){ if(uUnlit>0.5){ gl_FragColor=uColor; return; }
  vec3 N=normalize(vNrm); if(!gl_FrontFacing) N=-N; vec3 V=normalize(uEye-vWPos);
  vec3 L1=normalize(vec3(0.55,-0.45,0.72)); vec3 L2=normalize(vec3(-0.6,0.6,0.25));
  float d1=max(dot(N,L1),0.0), d2=max(dot(N,L2),0.0)*0.45;
  float hemi=0.25+0.14*clamp(N.z,-1.0,1.0);
  float spec=pow(max(dot(N,normalize(L1+V)),0.0),32.0)*0.34;
  gl_FragColor=vec4(uColor.rgb*(hemi+d1*0.85+d2)+vec3(spec), uColor.a); }`;
function mkS(t,s){const sh=gl.createShader(t);gl.shaderSource(sh,s);gl.compileShader(sh);if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(sh));return sh;}
const prog=gl.createProgram(); gl.attachShader(prog,mkS(gl.VERTEX_SHADER,VS)); gl.attachShader(prog,mkS(gl.FRAGMENT_SHADER,FS)); gl.linkProgram(prog); gl.useProgram(prog);
const aPos=gl.getAttribLocation(prog,'aPos'), aNrm=gl.getAttribLocation(prog,'aNrm');
const uMVP=gl.getUniformLocation(prog,'uMVP'), uModel=gl.getUniformLocation(prog,'uModel');
const uColor=gl.getUniformLocation(prog,'uColor'), uEye=gl.getUniformLocation(prog,'uEye'), uUnlit=gl.getUniformLocation(prog,'uUnlit');

function upload(m){
  const pi=b64ToInt16(m.p), ni=b64ToInt8(m.nr), pf=new Float32Array(pi.length), nf=new Float32Array(ni.length);
  for(let i=0;i<pi.length;i++) pf[i]=pi[i]*0.01;
  for(let i=0;i<ni.length;i++) nf[i]=ni[i]/127.0;
  const pb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,pb);gl.bufferData(gl.ARRAY_BUFFER,pf,gl.STATIC_DRAW);
  const nb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,nb);gl.bufferData(gl.ARRAY_BUFFER,nf,gl.STATIC_DRAW);
  return {pb,nb,count:m.n};
}
const M={}; for(const k in RAW) M[k]=upload(RAW[k]);

function makeCone(r0,r1,len,segs){
  const pos=[],nrm=[];
  for(let i=0;i<segs;i++){
    const a0=2*Math.PI*i/segs, a1=2*Math.PI*(i+1)/segs;
    const p0=[r0*Math.cos(a0),r0*Math.sin(a0),0], p1=[r0*Math.cos(a1),r0*Math.sin(a1),0];
    const p2=[r1*Math.cos(a1),r1*Math.sin(a1),len], p3=[r1*Math.cos(a0),r1*Math.sin(a0),len];
    pos.push(...p0,...p1,...p2, ...p0,...p2,...p3); for(let k=0;k<6;k++) nrm.push(0,0,1);
  }
  const pb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,pb);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(pos),gl.STATIC_DRAW);
  const nb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,nb);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(nrm),gl.STATIC_DRAW);
  return {pb,nb,count:pos.length/3};
}
const M_PLUME=makeCone(9.2,17.0,1.0,24), M_SPILL=makeCone(3.4,13.5,1.0,16), M_SHAFT=makeCone(1.8,1.8,1.0,12), M_HEAD=makeCone(4.4,0.0,1.0,14);

function m4Id(){return new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);}
function m4Mul(a,b){const o=new Float32Array(16);for(let c=0;c<4;c++)for(let r=0;r<4;r++)o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];return o;}
function m4T(x,y,z){return new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,x,y,z,1]);}
function m4S(x,y,z){return new Float32Array([x,0,0,0,0,y,0,0,0,0,z,0,0,0,0,1]);}
function m4Ry(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,0,-s,0,0,1,0,0,s,0,c,0,0,0,0,1]);}
function m4Rz(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,0,0,0,1]);}
function m4Persp(fov,asp,n,f){const t=1/Math.tan(fov/2),d=1/(n-f);return new Float32Array([t/asp,0,0,0,0,t,0,0,0,0,(f+n)*d,-1,0,0,2*f*n*d,0]);}
function m4Look(e,tg,u){
  let zx=e[0]-tg[0],zy=e[1]-tg[1],zz=e[2]-tg[2],zl=Math.hypot(zx,zy,zz);zx/=zl;zy/=zl;zz/=zl;
  let xx=u[1]*zz-u[2]*zy,xy=u[2]*zx-u[0]*zz,xz=u[0]*zy-u[1]*zx,xl=Math.hypot(xx,xy,xz);xx/=xl;xy/=xl;xz/=xl;
  let yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
  return new Float32Array([xx,yx,zx,0,xy,yy,zy,0,xz,yz,zz,0,-(xx*e[0]+xy*e[1]+xz*e[2]),-(yx*e[0]+yy*e[1]+yz*e[2]),-(zx*e[0]+zy*e[1]+zz*e[2]),1]);
}
function m4AlignZ(dx,dy,dz){const l=Math.hypot(dx,dy,dz)||1;dx/=l;dy/=l;dz/=l;return m4Mul(m4Rz(Math.atan2(dy,dx)),m4Ry(Math.acos(Math.max(-1,Math.min(1,dz)))));}

function solveIK(cfg, deg){
  const a=-deg*Math.PI/180, c=Math.cos(a), s=Math.sin(a);
  const px=cfg.hx+cfg.pdx*c+cfg.pdz*s, pz=cfg.hz-cfg.pdx*s+cfg.pdz*c;
  const dx=px-cfg.sx, dz=pz-cfg.sz, d=Math.hypot(dx,dz);
  let v=(cfg.hornR*cfg.hornR+d*d-cfg.rodLen*cfg.rodLen)/(2*cfg.hornR*d);
  v=Math.max(-1,Math.min(1,v));
  const ang=Math.atan2(dz,dx)-Math.acos(v);
  const hx=cfg.sx+cfg.hornR*Math.cos(ang), hz=cfg.sz+cfg.hornR*Math.sin(ang);
  return {px,pz,hx,hz,hornAng:ang,rodAng:Math.atan2(pz-hz,px-hx)};
}

function interpSweep(arr, deg){
  const d=Math.max(0,Math.min(58,deg));
  for(let i=0;i<arr.length-1;i++){
    const a=arr[i],b=arr[i+1];
    if(d>=a.paddle_deg && d<=b.paddle_deg){
      const t=(d-a.paddle_deg)/(b.paddle_deg-a.paddle_deg);
      return {fSide:a.f_side_n+(b.f_side_n-a.f_side_n)*t, axPct:a.axial_pct+(b.axial_pct-a.axial_pct)*t, jetPct:a.jet_intercepted_pct+(b.jet_intercepted_pct-a.jet_intercepted_pct)*t};
    }
  }
  const l=arr[arr.length-1]; return {fSide:l.f_side_n,axPct:l.axial_pct,jetPct:l.jet_intercepted_pct};
}

const opt={hull:true,plume:true,manual:false};
let joyX=0,joyY=0,throttle=0,spring=true;
let tP=[-20,-20], cP=[-90,-90,-90,-90];
let camYaw=0.68, camPitch=0.40, camDist=195, tgtZ=-22, drag=null;
function setCam(y,p,d){camYaw=y;camPitch=p;camDist=d;}
function toggleOpt(k){
  opt[k]=!opt[k];
  if(k==='hull') document.getElementById('btnHull').classList.toggle('active',opt.hull);
  if(k==='plume') document.getElementById('btnPlume').classList.toggle('active',opt.plume);
  if(k==='manual'){
    document.getElementById('btnManual').classList.toggle('active',opt.manual);
    document.getElementById('manualBox').style.display=opt.manual?'block':'none';
  }
}
function preset(jx,jy,thr){
  opt.manual=false; document.getElementById('btnManual').classList.remove('active'); document.getElementById('manualBox').style.display='none';
  joyX=jx; joyY=jy; throttle=thr; document.getElementById('rngThr').value=thr; updateJoyKnob();
}

const joyEl=document.getElementById('joy'), knobEl=document.getElementById('knob');
let joyDrag=false;
function updateJoyKnob(){
  knobEl.style.left=(50+joyX*38)+'%'; knobEl.style.top=(50-joyY*38)+'%';
  document.getElementById('joyTxt').textContent=`X:${Math.round(joyX*100)}% Y:${Math.round(joyY*100)}%`;
}
function joyEvt(e){
  const r=joyEl.getBoundingClientRect();
  let nx=((e.touches?e.touches[0].clientX:e.clientX)-(r.left+r.width/2))/(r.width*0.39);
  let ny=-((e.touches?e.touches[0].clientY:e.clientY)-(r.top+r.height/2))/(r.width*0.39);
  const m=Math.hypot(nx,ny); if(m>1){nx/=m;ny/=m;}
  joyX=nx; joyY=ny; updateJoyKnob();
}
joyEl.addEventListener('pointerdown',e=>{joyDrag=true;joyEl.setPointerCapture(e.pointerId);joyEvt(e);});
joyEl.addEventListener('pointermove',e=>{if(joyDrag)joyEvt(e);});
joyEl.addEventListener('pointerup',()=>{joyDrag=false;if(spring){joyX=0;joyY=0;updateJoyKnob();}});
document.getElementById('chkSpring').addEventListener('change',e=>{spring=e.target.checked;if(spring&&!joyDrag){joyX=0;joyY=0;updateJoyKnob();}});
document.getElementById('rngThr').addEventListener('input',e=>{throttle=parseFloat(e.target.value);});
['mt1','mt2'].forEach((id,i)=>document.getElementById(id).addEventListener('input',e=>{tP[i]=parseFloat(e.target.value);document.getElementById(id+'v').textContent=tP[i].toFixed(1)+'°';}));
['mc1','mc2','mc3','mc4'].forEach((id,i)=>document.getElementById(id).addEventListener('input',e=>{cP[i]=parseFloat(e.target.value);document.getElementById(id+'v').textContent=cP[i].toFixed(1)+'°';}));

const keys={}; window.addEventListener('keydown',e=>keys[e.key.toLowerCase()]=true); window.addEventListener('keyup',e=>keys[e.key.toLowerCase()]=false);
const canvas=document.getElementById('gl');
canvas.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY,yaw:camYaw,pitch:camPitch};canvas.setPointerCapture(e.pointerId);});
canvas.addEventListener('pointermove',e=>{if(!drag)return;camYaw=drag.yaw-(e.clientX-drag.x)*0.008;camPitch=Math.max(-1.45,Math.min(1.48,drag.pitch+(e.clientY-drag.y)*0.008));});
canvas.addEventListener('pointerup',()=>drag=null);
canvas.addEventListener('wheel',e=>{e.preventDefault();camDist=Math.max(70,Math.min(380,camDist+e.deltaY*0.16));},{passive:false});

function draw(m,model,vp,col,unlit=false){
  gl.bindBuffer(gl.ARRAY_BUFFER,m.pb); gl.vertexAttribPointer(aPos,3,gl.FLOAT,false,0,0); gl.enableVertexAttribArray(aPos);
  gl.bindBuffer(gl.ARRAY_BUFFER,m.nb); gl.vertexAttribPointer(aNrm,3,gl.FLOAT,false,0,0); gl.enableVertexAttribArray(aNrm);
  gl.uniformMatrix4fv(uModel,false,model); gl.uniformMatrix4fv(uMVP,false,m4Mul(vp,model));
  gl.uniform4fv(uColor,col); gl.uniform1f(uUnlit,unlit?1:0); gl.drawArrays(gl.TRIANGLES,0,m.count);
}
function resize(){const d=Math.min(window.devicePixelRatio||1,2),w=canvas.clientWidth,h=canvas.clientHeight;if(canvas.width!==Math.round(w*d)||canvas.height!==Math.round(h*d)){canvas.width=Math.round(w*d);canvas.height=Math.round(h*d);}gl.viewport(0,0,canvas.width,canvas.height);}

function frame(ts){
  resize();
  if(!joyDrag && !opt.manual){
    let kx=(keys['d']||keys['arrowright']?1:0)-(keys['a']||keys['arrowleft']?1:0);
    let ky=(keys['w']||keys['arrowup']?1:0)-(keys['s']||keys['arrowdown']?1:0);
    if(kx||ky){const l=Math.hypot(kx,ky);joyX=kx/l;joyY=ky/l;updateJoyKnob();}
    else if(spring&&(Math.abs(joyX)>0.001||Math.abs(joyY)>0.001)){joyX*=0.82;joyY*=0.82;if(Math.abs(joyX)<0.005)joyX=0;if(Math.abs(joyY)<0.005)joyY=0;updateJoyKnob();}
  }

  // Option B: 2-phase collision-free throttle interlock
  // 0..18%: diagonal paddles fold smoothly down to -90 deg before blunt throttle jaws leave -20 deg
  // 18..100%: blunt throttle jaws sweep cleanly from -20 deg -> +58 deg full shutoff
  const cornerAllow = Math.max(0, Math.min(1, 1 - throttle / 18.0));
  const jawFrac = Math.max(0, Math.min(1, (throttle - 12.0) / 88.0));
  const jawDeg = P.T.openDeg + jawFrac * (P.T.closeDeg - P.T.openDeg);
  document.getElementById('thrTxt').textContent = `${throttle.toFixed(0)}% (${jawDeg.toFixed(1)}°)`;

  const badge = document.getElementById('interlockBadge');
  if(!opt.manual){
    // 2 opposed cardinal paddles are STRICTLY THROTTLE-ONLY
    tP[0] = jawDeg;
    tP[1] = jawDeg;

    // 4 wide diagonal paddles are STRICTLY TVC-ONLY (360-deg coverage: 1 paddle on diagonals, 2-paddle V-scoop on cardinals)
    // Project stick command onto the inward-push direction of each corner paddle:
    // C1 (45 deg) pushes plume toward -45 deg (-X, -Y)
    // C2 (135 deg) pushes plume toward -135 deg (+X, -Y)
    // C3 (225 deg) pushes plume toward +45 deg (+X, +Y)
    // C4 (315 deg) pushes plume toward +135 deg (-X, +Y)
    const invSqrt2 = 0.70710678;
    const cCmd = [
      Math.max(0, (-joyX - joyY) * invSqrt2),
      Math.max(0, ( joyX - joyY) * invSqrt2),
      Math.max(0, ( joyX + joyY) * invSqrt2),
      Math.max(0, (-joyX + joyY) * invSqrt2),
    ];
    // Boost cardinal 2-paddle pairs cleanly up to full +38 deg stroke
    const maxCmd = Math.max(...cCmd, 1e-6);
    const stickMag = Math.min(1.0, Math.hypot(joyX, joyY));
    const gain = stickMag / maxCmd;
    for(let i=0;i<4;i++){
      const active = Math.min(1.0, cCmd[i] * gain) * cornerAllow;
      cP[i] = P.C.foldDeg + active * (P.C.activeDeg - P.C.foldDeg);
    }
  }

  if(throttle > 12){badge.textContent='OPTION B INTERLOCK · THROTTLE JAWS ENGAGED';badge.className='badge';}
  else if(throttle > 0.5){badge.textContent='INTERLOCK · FOLDING TVC PADDLES TO -90°';badge.className='badge';}
  else {badge.textContent='TVC ACTIVE · JAWS PARKED -20°';badge.className='badge safe';}

  // Physics estimate: 22.5 mm wide concave diagonal paddles (~95% of full cardinal TVC efficiency)
  const fBase = 275.0;
  const sT = tP.map(d => interpSweep(P.sweepAvg, d));
  const cEff = cP.map(d => d <= 0 ? 0 : interpSweep(P.sweepAvg, d).fSide * 0.94);
  const fX = 0.70710678 * ((cEff[1] + cEff[2]) - (cEff[0] + cEff[3]));
  const fY = 0.70710678 * ((cEff[2] + cEff[3]) - (cEff[0] + cEff[1]));
  const fSideMag = Math.hypot(fX, fY);
  const tAxPct = (sT[0].axPct + sT[1].axPct) * 0.5;
  const cAxLoss = cP.reduce((acc, d) => acc + (d > 0 ? (100 - interpSweep(P.sweepAvg, d).axPct) * 0.45 : 0), 0);
  const axPct = Math.max(0, tAxPct - cAxLoss);
  const fZ = fBase * (axPct / 100);
  const gimbalDeg = Math.atan2(fSideMag, Math.max(0.01, fZ)) * 180 / Math.PI;

  const eye=[camDist*Math.cos(camPitch)*Math.cos(camYaw),camDist*Math.cos(camPitch)*Math.sin(camYaw),tgtZ+camDist*Math.sin(camPitch)];
  const vp=m4Mul(m4Persp(0.68,canvas.width/Math.max(1,canvas.height),1.0,950.0),m4Look(eye,[0,0,tgtZ],[0,0,1]));
  gl.clearColor(0,0,0,0); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.uniform3fv(uEye,eye);

  draw(M.motor,m4Id(),vp,[0.20,0.23,0.28,1]);
  draw(M.nozzle,m4Id(),vp,[0.28,0.29,0.33,1]);
  // 2-piece bolted split-clamp crown & saddle
  draw(M.crown_half,m4Id(),vp,[0.74,0.78,0.82,1]);
  draw(M.crown_half,m4Rz(Math.PI),vp,[0.66,0.71,0.76,1]);
  draw(M.saddle_half,m4Id(),vp,[0.80,0.62,0.24,1]);
  draw(M.saddle_half,m4Rz(Math.PI),vp,[0.72,0.55,0.20,1]);

  // 2 opposed cardinal blunt throttle-only channels (0 deg, 180 deg)
  const tAzs = [0, Math.PI];
  for(let i=0;i<2;i++){
    const Rz=m4Rz(tAzs[i]), ik=solveIK(P.T,tP[i]);
    draw(M.servo_t,Rz,vp,[0.12,0.38,0.72,1]);
    draw(M.horn_t,m4Mul(Rz,m4Mul(m4T(P.T.sx,0,P.T.sz),m4Ry(-ik.hornAng))),vp,[0.84,0.20,0.20,1]);
    draw(M.rod_t,m4Mul(Rz,m4Mul(m4T(ik.hx,0,ik.hz),m4Ry(-ik.rodAng))),vp,[0.84,0.87,0.90,1]);
    draw(M.paddle_t,m4Mul(Rz,m4Mul(m4T(P.T.hx,0,P.T.hz),m4Ry(-tP[i]*Math.PI/180))),vp,[0.25,0.28,0.33,1]);
    draw(M.pin_ht,m4Mul(Rz,m4T(P.T.hx,0,P.T.hz)),vp,[0.62,0.66,0.72,1]);
    draw(M.pin_pt,m4Mul(Rz,m4T(ik.px,0,ik.pz)),vp,[0.62,0.66,0.72,1]);
    draw(M.pin_st,m4Mul(Rz,m4T(ik.hx,0,ik.hz)),vp,[0.62,0.66,0.72,1]);
  }
  // 4 diagonal wide TVC-only channels (45, 135, 225, 315 deg)
  for(let i=0;i<4;i++){
    const Rz=m4Rz((i*90+45)*Math.PI/180), ik=solveIK(P.C,cP[i]);
    draw(M.servo_c,Rz,vp,[0.10,0.58,0.60,1]);
    draw(M.horn_c,m4Mul(Rz,m4Mul(m4T(P.C.sx,0,P.C.sz),m4Ry(-ik.hornAng))),vp,[0.92,0.48,0.12,1]);
    draw(M.rod_c,m4Mul(Rz,m4Mul(m4T(ik.hx,0,ik.hz),m4Ry(-ik.rodAng))),vp,[0.86,0.88,0.91,1]);
    draw(M.paddle_c,m4Mul(Rz,m4Mul(m4T(P.C.hx,0,P.C.hz),m4Ry(-cP[i]*Math.PI/180))),vp,[0.62,0.51,0.40,1]);
    draw(M.pin_hc,m4Mul(Rz,m4T(P.C.hx,0,P.C.hz)),vp,[0.62,0.66,0.72,1]);
    draw(M.pin_pc,m4Mul(Rz,m4T(ik.px,0,ik.pz)),vp,[0.62,0.66,0.72,1]);
    draw(M.pin_sc,m4Mul(Rz,m4T(ik.hx,0,ik.hz)),vp,[0.62,0.66,0.72,1]);
  }

  if(opt.hull){
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
    draw(M.hull,m4Id(),vp,[0.76,0.82,0.88,0.22]);
    gl.depthMask(true); gl.disable(gl.BLEND);
  }
  if(opt.plume){
    const pulse=0.94+0.08*Math.sin(ts*0.045);
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA,gl.ONE); gl.depthMask(false);
    if(axPct>1.5){
      const plen=(26+78*(axPct/100))*pulse;
      const gX=fX/fBase, gY=fY/fBase, gZ=Math.max(0.12,fZ/fBase);
      const Pm=m4Mul(m4T(0,0,0.5),m4Mul(m4AlignZ(gX,gY,gZ),m4S(1,1,plen)));
      draw(M_PLUME,Pm,vp,[1.0,0.56,0.14,0.42*Math.min(1,axPct/60)],true);
      draw(M_PLUME,m4Mul(m4T(0,0,0.5),m4Mul(m4AlignZ(gX,gY,gZ),m4S(0.55,0.55,plen*0.72))),vp,[1.0,0.92,0.55,0.65*Math.min(1,axPct/60)],true);
    }
    // Blunt 2-jaw clamshell spills radially out the two wide-open +-Y corridors (90 & 270 deg) + under +-X lips
    const jpAvg = (sT[0].jetPct + sT[1].jetPct) * 0.005;
    if(jpAvg > 0.02){
      for(const az of [Math.PI*0.5, -Math.PI*0.5]){
        const Sm=m4Mul(m4Rz(az),m4Mul(m4T(6.0,0,10.5),m4Mul(m4Ry(Math.PI/2),m4S(1.15,1.15,(18+54*jpAvg)*pulse))));
        draw(M_SPILL,Sm,vp,[1.0,0.52,0.12,Math.min(0.68,0.22+0.55*jpAvg)],true);
      }
      for(const az of [0, Math.PI]){
        const Sm=m4Mul(m4Rz(az),m4Mul(m4T(12.0,0,8.2),m4Mul(m4Ry(Math.PI/2 + 0.07),m4S(0.75,0.75,(12+34*jpAvg)*pulse))));
        draw(M_SPILL,Sm,vp,[1.0,0.46,0.08,Math.min(0.45,0.14+0.38*jpAvg)],true);
      }
    }
    gl.depthMask(true); gl.disable(gl.BLEND);
    const vLen=Math.hypot(fX,fY,fZ)/fBase*72;
    if(vLen>4){
      const Am=m4Mul(m4T(0,0,12),m4AlignZ(fX,fY,fZ));
      draw(M_SHAFT,m4Mul(Am,m4S(1,1,vLen)),vp,[0.24,0.94,0.56,1],true);
      draw(M_HEAD,m4Mul(Am,m4Mul(m4T(0,0,vLen),m4S(1,1,12))),vp,[0.35,1.0,0.66,1],true);
    }
  }

  document.getElementById('hAxial').textContent=`${fZ.toFixed(1)} N (${axPct.toFixed(1)}%)`;
  document.getElementById('hSide').textContent=`${fX.toFixed(1)}, ${fY.toFixed(1)} N`;
  document.getElementById('hGimbal').textContent=`${gimbalDeg.toFixed(1)}°`;
  document.getElementById('hT').textContent=tP.map(v=>v.toFixed(0)+'°').join(' / ');
  document.getElementById('hC').textContent=cP.map(v=>v.toFixed(0)+'°').join(' / ');
  document.getElementById('hSpill').textContent=throttle<0.5?'0% (Parked Open)':`${throttle.toFixed(0)}% closed`;
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
</script>
</body>
</html>
"""

html = html.replace("__PARAMS__", json.dumps(params)).replace("__MESHES__", json.dumps(meshes))
with open(OUT_HTML, "w", encoding="utf-8") as f:
    f.write(html)

print(json.dumps({
    "html_path": OUT_HTML,
    "size_kb": round(os.path.getsize(OUT_HTML) / 1024.0, 1),
    "rod_t_len_mm": v5.ROD_T_LEN,
    "rod_c_len_mm": v5.ROD_C_LEN,
    "external_urls": ("http://" in html) or ("https://" in html),
}))
part = v5.build_corner_paddle_local()
