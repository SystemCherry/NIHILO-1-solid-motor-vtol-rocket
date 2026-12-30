import base64
import json
import math
import os
import sys
import numpy as np
from build123d import *

ROOT = r"c:\Cherry's projects\Solid Motor VTOL Rocket"
OUT_HTML = os.path.join(ROOT, "media", "tvc_v6_1_joystick_sim.html")
os.makedirs(os.path.dirname(OUT_HTML), exist_ok=True)

if os.path.join(ROOT, "sim") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "sim"))

import build_tvc_v6_1_cad as v61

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


def build_local_pin_y(radius, length, y_center):
    with BuildPart() as p:
        with Locations((0.0, y_center, 0.0)):
            Cylinder(radius, length, rotation=(90, 0, 0))
    return p.part


def build_local_pin_z(radius, length):
    with BuildPart() as p:
        Cylinder(radius, length)
    return p.part


def shape_to_b64_mesh(shape, tol=0.16):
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


meshes = {
    "hull": shape_to_b64_mesh(v61.build_hull_viewing_window(), tol=0.30),
    "bulkhead": shape_to_b64_mesh(v61.build_thrust_bulkhead(), tol=0.22),
    "yoke_up": shape_to_b64_mesh(v61.build_cardan_upper_yoke(), tol=0.14),
    "spider": shape_to_b64_mesh(v61.build_cardan_spider(), tol=0.14),
    "yoke_lo": shape_to_b64_mesh(v61.build_cardan_lower_yoke(), tol=0.14),
    "tvc_ring": shape_to_b64_mesh(v61.build_tvc_bearing_ring(), tol=0.22),
    "bearing1": shape_to_b64_mesh(v61.build_swivel_bearing_local(0.0, 1), tol=0.15),
    "bearing2": shape_to_b64_mesh(v61.build_swivel_bearing_local(90.0, 2), tol=0.15),
    "turret": shape_to_b64_mesh(v61.build_swivel_turret_cradle_local(), tol=0.16),
    "servo_tvc": shape_to_b64_mesh(v61.build_swivel_servo_local(), tol=0.18),
    "horn_tvc": shape_to_b64_mesh(v61.build_double_shear_tvc_horn_local(), tol=0.14),
    "rod_tvc": shape_to_b64_mesh(v61.build_heavy_1dof_link_bar(), tol=0.14),
    "swivel_blk": shape_to_b64_mesh(v61.build_collar_swivel_block_local(), tol=0.14),
    "clevis_fork": shape_to_b64_mesh(v61.build_collar_clevis_fork_local(), tol=0.14),
    "motor": shape_to_b64_mesh(v61.build_full_rms54_motor(), tol=0.22),
    "nozzle": shape_to_b64_mesh(v61.build_nozzle_local(), tol=0.15),
    "collar_a": shape_to_b64_mesh(v61.build_tvc_gimbal_collar_half(True), tol=0.16),
    "collar_b": shape_to_b64_mesh(v61.build_tvc_gimbal_collar_half(False), tol=0.16),
    "th_crown": shape_to_b64_mesh(v61.build_throttle_crown_half(), tol=0.16),
    "th_saddle": shape_to_b64_mesh(v61.build_throttle_saddle_half(), tol=0.18),
    "servo_th": shape_to_b64_mesh(v61.build_servo_box(
        v61.TH_SERVO_X_MIN, v61.TH_SERVO_THICK_X, v61.TH_SERVO_Y_MIN, v61.TH_SERVO_H_Y,
        v61.TH_SERVO_Z_BOT, v61.TH_SERVO_LEN_Z, v61.TH_SHAFT_X, v61.TH_SHAFT_Z,
        v61.COL_TH_SERVO, "sth", 0.0,
    ), tol=0.20),
    "horn_th": shape_to_b64_mesh(build_local_bar(v61.TH_HORN_R, 7.6, 3.0, v61.LINK_PIN_R, -4.2), tol=0.14),
    "rod_th": shape_to_b64_mesh(build_local_bar(v61.TH_ROD_LEN, 6.2, v61.TH_ROD_THICK, v61.LINK_PIN_R, 0.0), tol=0.14),
    "paddle": shape_to_b64_mesh(v61.build_blunt_throttle_paddle_local(), tol=0.14),
    "pin_th_h": shape_to_b64_mesh(build_local_pin_y(v61.HINGE_PIN_R, 16.4, 0.0), tol=0.14),
    "pin_th_p": shape_to_b64_mesh(build_local_pin_y(v61.LINK_PIN_R, 16.0, 0.0), tol=0.14),
    "pin_th_s": shape_to_b64_mesh(build_local_pin_y(v61.LINK_PIN_R, 8.2, -1.9), tol=0.14),
    "pin_m4": shape_to_b64_mesh(build_local_pin_y(v61.TVC_PIN_R, 10.0, v61.TVC_V_HORN), tol=0.14),
    "pin_m5_v": shape_to_b64_mesh(build_local_pin_z(v61.TVC_VPIN_R, 25.0), tol=0.14),
}

params = {
    "maxDeg": v61.TVC_MAX_DEG,
    "nozZ": v61.NOZZLE_EXIT_Z,
    "tvc": {
        "collarZ": v61.TVC_COLLAR_Z,
        "lugR": v61.TVC_LUG_R,
        "swivOff": v61.TVC_SWIVEL_OFF,
        "swivU": v61.TVC_SWIVEL_U,
        "swivV": v61.TVC_SWIVEL_V,
        "vHorn": v61.TVC_V_HORN,
        "uShaft": v61.TVC_U_SHAFT,
        "zShaft": v61.TVC_SHAFT_Z,
        "hornR": v61.TVC_HORN_R,
        "rodLen": v61.TVC_ROD_LEN,
    },
    "th": {
        "hx": v61.TH_HINGE_X, "hz": v61.TH_HINGE_Z,
        "pdx": round(v61.PIN_T_DX, 6), "pdz": round(v61.PIN_T_DZ, 6),
        "sx": v61.TH_SHAFT_X, "sz": v61.TH_SHAFT_Z,
        "hornR": v61.TH_HORN_R, "rodLen": v61.TH_ROD_LEN,
        "openDeg": v61.THROTTLE_OPEN_DEG, "closeDeg": v61.THROTTLE_CLOSE_DEG,
    },
    "sweepAvg": analysis["tvc_sweep_avg_275N"],
}

html = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>M2 TVC v6.1 — Free-Bearing Swivel Turret Servos + Heavy 800N 1-DOF Linkages</title>
<style>
  * { box-sizing: border-box; user-select: none; }
  html, body { margin:0; height:100%; background:#0a0f16; color:#e6edf3; font-family:system-ui,-apple-system,Segoe UI,sans-serif; overflow:hidden; }
  .app { display:grid; grid-template-columns: 1fr 345px; height:100vh; }
  .view { position:relative; overflow:hidden; background:radial-gradient(circle at 50% 45%, #172334 0%, #090d14 78%); }
  canvas { width:100%; height:100%; display:block; cursor:grab; }
  canvas:active { cursor:grabbing; }
  .topbar { position:absolute; top:12px; left:14px; right:14px; display:flex; justify-content:space-between; align-items:center; pointer-events:none; gap:10px; }
  .title-card { background:#101722cc; border:1px solid #283546; border-radius:10px; padding:8px 13px; backdrop-filter:blur(6px); }
  .title-card h1 { margin:0; font-size:14px; font-weight:700; }
  .title-card p { margin:2px 0 0; font-size:11px; color:#91a0b3; }
  .badge { background:#23863626; border:1px solid #3fb95066; color:#58e6a0; font-size:11px; font-weight:700; padding:4px 10px; border-radius:99px; }
  .hud { position:absolute; left:14px; bottom:14px; background:#0e1520d9; border:1px solid #283546; border-radius:10px; padding:10px 13px; min-width:315px; font-size:11.2px; pointer-events:none; }
  .hud .grid { display:grid; grid-template-columns:1fr auto; gap:3px 14px; }
  .hud .lbl { color:#8b9bb0; }
  .hud .val { font-variant-numeric:tabular-nums; font-weight:600; text-align:right; }
  .hud .val.hi { color:#58e6a0; }
  .hud .val.warn { color:#ffb85c; }
  .hud .val.teal { color:#4fd1c5; }
  .cam-bar { position:absolute; right:14px; bottom:14px; display:flex; gap:6px; flex-wrap:wrap; justify-content:flex-end; }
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
  .knob { position:absolute; width:36px; height:36px; border-radius:50%; left:50%; top:50%; transform:translate(-50%,-50%); background:radial-gradient(circle at 35% 30%, #5eead4, #0d9488 72%); border:2px solid #ccfbf1; box-shadow:0 4px 16px #0008, 0 0 12px #0d948866; pointer-events:none; }
  .row { display:flex; align-items:center; justify-content:space-between; gap:8px; font-size:11px; margin:3px 0; }
  input[type=range] { width:100%; accent-color:#f59e0b; cursor:pointer; }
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
        <h1>M2 TVC v6.1 — Free-Bearing Swivel Servos + 800N 1-DOF Linkages</h1>
        <p>6000-2RS Swivel Turrets · 9.5×5.2 mm 7075-T6 Flat Links · Double-Shear M4/M5/M6 Pins · Lowered -162 mm Collar (+45% Torque)</p>
      </div>
      <div class="badge">800 N RATED · ZERO BALL JOINTS</div>
    </div>
    <div class="hud">
      <div class="grid">
        <span class="lbl">Gimbal Tilt (Pitch, Yaw)</span><span class="val teal" id="hTilt">0.0°, 0.0° (0.0°)</span>
        <span class="lbl">Turret Swivel ψ (TVC1 / TVC2)</span><span class="val warn" id="hPsi">0.0° / 0.0°</span>
        <span class="lbl">TVC Horns (TVC1 / TVC2)</span><span class="val teal" id="hTvcH">-30.5° / -30.5°</span>
        <span class="lbl">Clevis Roll β (TVC1 / TVC2)</span><span class="val" id="hBeta">0.0° / 0.0°</span>
        <span class="lbl">Axial Thrust (Fz)</span><span class="val hi" id="hAxial">275.0 N (100.0%)</span>
        <span class="lbl">Side Force (Fx, Fy)</span><span class="val" id="hSide">0.0, 0.0 N</span>
        <span class="lbl">Blunt Throttle Jaws</span><span class="val warn" id="hTh">-20.0° (100% Open)</span>
      </div>
    </div>
    <div class="cam-bar">
      <button onclick="setCam(0.75,0.20,420,-135)">Full Bay</button>
      <button onclick="setCam(0.62,0.16,185,-128)">Swivel Turret Close-Up</button>
      <button onclick="setCam(0.78,0.12,210,-15)">Cardan U-Joint</button>
      <button onclick="setCam(0.70,-0.25,250,-255)">Nozzle &amp; Jaws</button>
    </div>
  </div>
  <div class="panel">
    <div class="sec">
      <h2><span>2-Axis Gimbal Joystick (±8.0°)</span><span class="mono" id="joyTxt">P:0.0° Y:0.0°</span></h2>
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
      <h2><span>2-Jaw Blunt Throttle (Independent!)</span><span class="mono" id="thrTxt">0% (-20.0°)</span></h2>
      <input type="range" id="rngThr" min="0" max="100" step="0.5" value="0" />
    </div>
    <div class="sec">
      <h2><span>Presets &amp; Display</span></h2>
      <div class="btn-grid">
        <button onclick="preset(0,0,0)">Neutral Open</button>
        <button onclick="preset(1,0,0)">Pitch +8.0°</button>
        <button onclick="preset(0,1,0)">Yaw +8.0°</button>
        <button onclick="preset(0.707,0.707,50)">8° Diag + 50% Thr</button>
        <button onclick="preset(0.707,0.707,100)">8° Diag + Shutoff</button>
        <button onclick="toggleDemo()" id="btnDemo">Orbit Demo</button>
        <button id="btnHull" class="active" onclick="toggleOpt('hull')">Ø190 Window Hull</button>
        <button id="btnPlume" class="active" onclick="toggleOpt('plume')">Exhaust Plume</button>
      </div>
    </div>
    <div class="sec">
      <h2><span>v6.1 800 N Load Path</span></h2>
      <div style="font-size:10.5px;color:#9eb0c6;line-height:1.48;">
        • <b>Free-Bearing Swivel Servos:</b> 2× `6000-2RS` (`10×26×8 mm`, `C₀ = 1,960 N`, `2.45×` FoS @ 800 N) turrets rotate freely by `ψ ∈ [-34°, +45°]` so each link stays 100% 1-DOF planar.<br/>
        • <b>Heavy 1-DOF Flat Link:</b> `9.5 × 5.2 mm` 7075-T6 bar (`31×` axial / `61×` buckling FoS @ 800 N) with `M4` double-shear pins (`5.3×` 316-SS / `18.8×` 12.9) at both CNC clevis horn &amp; 3-pin collar fork.<br/>
        • <b>Lowered Collar:</b> `Z = -162 mm` (`+15.7%` lever arm) + `20 mm` double-shear horn → <b>20.7 N·m</b> gimbal torque (`+45%` vs v6) at `~105°/s`.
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
  vec3 L1=normalize(vec3(0.55,0.45,0.72)); vec3 L2=normalize(vec3(-0.6,-0.5,0.35));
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
const M_PLUME=makeCone(9.2,18.0,1.0,24), M_SPILL=makeCone(3.4,13.5,1.0,16);

function m4Id(){return new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);}
function m4Mul(a,b){const o=new Float32Array(16);for(let c=0;c<4;c++)for(let r=0;r<4;r++)o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];return o;}
function m4T(x,y,z){return new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,x,y,z,1]);}
function m4S(x,y,z){return new Float32Array([x,0,0,0,0,y,0,0,0,0,z,0,0,0,0,1]);}
function m4Rx(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([1,0,0,0,0,c,s,0,0,-s,c,0,0,0,0,1]);}
function m4Ry(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,0,-s,0,0,1,0,0,s,0,c,0,0,0,0,1]);}
function m4Rz(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,0,0,0,1]);}
function m4Persp(fov,asp,n,f){const t=1/Math.tan(fov/2),d=1/(n-f);return new Float32Array([t/asp,0,0,0,0,t,0,0,0,0,(f+n)*d,-1,0,0,2*f*n*d,0]);}
function m4Look(e,tg,u){
  let zx=e[0]-tg[0],zy=e[1]-tg[1],zz=e[2]-tg[2],zl=Math.hypot(zx,zy,zz);zx/=zl;zy/=zl;zz/=zl;
  let xx=u[1]*zz-u[2]*zy,xy=u[2]*zx-u[0]*zz,xz=u[0]*zy-u[1]*zx,xl=Math.hypot(xx,xy,xz);xx/=xl;xy/=xl;xz/=xl;
  let yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
  return new Float32Array([xx,yx,zx,0,xy,yy,zy,0,xz,yz,zz,0,-(xx*e[0]+xy*e[1]+xz*e[2]),-(yx*e[0]+yy*e[1]+yz*e[2]),-(zx*e[0]+zy*e[1]+zz*e[2]),1]);
}

function rotY(v,deg){const a=deg*Math.PI/180,c=Math.cos(a),s=Math.sin(a);return [v[0]*c+v[2]*s,v[1],-v[0]*s+v[2]*c];}
function rotX(v,deg){const a=deg*Math.PI/180,c=Math.cos(a),s=Math.sin(a);return [v[0],v[1]*c-v[2]*s,v[1]*s+v[2]*c];}
function rotZ(v,deg){const a=deg*Math.PI/180,c=Math.cos(a),s=Math.sin(a);return [v[0]*c-v[1]*s,v[0]*s+v[1]*c,v[2]];}
function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
function cardanPt(v,p,y){return rotX(rotY(v,-p),y);}
function cardanInv(v,p,y){return rotY(rotX(v,-y),p);}

function solveSwivelTurretIK(lugLoc, azDeg, pitchDeg, yawDeg){
  const pv = cardanPt(lugLoc, pitchDeg, yawDeg);
  const pvs = rotZ(pv, -azDeg);
  const dx = pvs[0] - P.tvc.swivU, dy = pvs[1] - P.tvc.swivV;
  const dxy = Math.hypot(dx, dy);
  const uv = -Math.sqrt(Math.max(1.0, dxy*dxy - P.tvc.vHorn*P.tvc.vHorn));
  let psi = Math.atan2(dy, dx) - Math.atan2(P.tvc.vHorn, uv);
  psi = ((psi + Math.PI) % (2*Math.PI) + 2*Math.PI) % (2*Math.PI) - Math.PI;
  const psiDeg = psi * 180 / Math.PI;

  const totAz = azDeg + psiDeg;
  const uHat = rotZ([1,0,0], totAz);
  const nHat = rotZ([0,1,0], totAz);

  const nc = cardanInv(nHat, pitchDeg, yawDeg);
  let alpha = Math.atan2(-nc[0], nc[1]);
  let xaw = cardanPt([Math.cos(alpha), Math.sin(alpha), 0], pitchDeg, yawDeg);
  if(dot(xaw, uHat) < 0){ alpha += Math.PI; xaw = [-xaw[0], -xaw[1], -xaw[2]]; }
  const yawV = cardanPt([-Math.sin(alpha), Math.cos(alpha), 0], pitchDeg, yawDeg);
  const zcw  = cardanPt([0, 0, 1], pitchDeg, yawDeg);
  const beta = Math.atan2(dot(nHat, zcw), dot(nHat, yawV));

  const ph = [pv[0]+P.tvc.swivOff*xaw[0], pv[1]+P.tvc.swivOff*xaw[1], pv[2]+P.tvc.swivOff*xaw[2]];
  const sww = rotZ([P.tvc.swivU, P.tvc.swivV, 0], azDeg);
  const dp = [ph[0]-sww[0], ph[1]-sww[1], ph[2]-sww[2]];
  const uh = dot(dp, uHat), zh = ph[2];

  const du = uh - P.tvc.uShaft, dz = zh - P.tvc.zShaft, d = Math.hypot(du, dz);
  let v = (P.tvc.hornR*P.tvc.hornR + d*d - P.tvc.rodLen*P.tvc.rodLen) / (2*P.tvc.hornR*d);
  v = Math.max(-1, Math.min(1, v));
  const base = Math.atan2(dz, du), a1 = base + Math.acos(v), a2 = base - Math.acos(v);
  const hornAng = (Math.cos(a1) > Math.cos(a2)) ? a1 : a2;
  const hu = P.tvc.uShaft + P.tvc.hornR*Math.cos(hornAng);
  const hz = P.tvc.zShaft + P.tvc.hornR*Math.sin(hornAng);
  const rodAng = Math.atan2(zh - hz, uh - hu);
  return {pv, psi, psiDeg, alpha, beta, betaDeg: beta*180/Math.PI, hornAng, hornDeg: hornAng*180/Math.PI, rodAng, hu, hz, uh, zh};
}

function solveThrottleIK(deg){
  const a=deg*Math.PI/180, c=Math.cos(a), s=Math.sin(a);
  const px=P.th.hx+P.th.pdx*c+P.th.pdz*s, pz=P.th.hz-P.th.pdx*s+P.th.pdz*c;
  const dx=px-P.th.sx, dz=pz-P.th.sz, d=Math.hypot(dx,dz);
  let v=(P.th.hornR*P.th.hornR+d*d-P.th.rodLen*P.th.rodLen)/(2*P.th.hornR*d);
  v=Math.max(-1,Math.min(1,v));
  const ang=Math.atan2(dz,dx)+Math.acos(v);
  const hx=P.th.sx+P.th.hornR*Math.cos(ang), hz=P.th.sz+P.th.hornR*Math.sin(ang);
  return {px,pz,hx,hz,hornAng:ang,rodAng:Math.atan2(pz-hz,px-hx)};
}

function interpSweep(arr, deg){
  const d=Math.max(0,Math.min(58,deg));
  for(let i=0;i<arr.length-1;i++){
    const a=arr[i],b=arr[i+1];
    if(d>=a.paddle_deg && d<=b.paddle_deg){
      const t=(d-a.paddle_deg)/(b.paddle_deg-a.paddle_deg);
      return {axPct:a.axial_pct+(b.axial_pct-a.axial_pct)*t, jetPct:a.jet_intercepted_pct+(b.jet_intercepted_pct-a.jet_intercepted_pct)*t};
    }
  }
  const l=arr[arr.length-1]; return {axPct:l.axial_pct,jetPct:l.jet_intercepted_pct};
}

const opt={hull:true,plume:true,demo:false};
let joyX=0,joyY=0,throttle=0,spring=true;
let camYaw=0.75, camPitch=0.20, camDist=420, tgtZ=-135, drag=null;
function setCam(y,p,d,tz){camYaw=y;camPitch=p;camDist=d;if(tz!==undefined)tgtZ=tz;}
function toggleOpt(k){
  opt[k]=!opt[k];
  if(k==='hull') document.getElementById('btnHull').classList.toggle('active',opt.hull);
  if(k==='plume') document.getElementById('btnPlume').classList.toggle('active',opt.plume);
}
function toggleDemo(){
  opt.demo=!opt.demo;
  document.getElementById('btnDemo').classList.toggle('active',opt.demo);
}
function preset(jx,jy,thr){
  opt.demo=false; document.getElementById('btnDemo').classList.remove('active');
  joyX=jx; joyY=jy; throttle=thr; document.getElementById('rngThr').value=thr; updateJoyKnob();
}

const joyEl=document.getElementById('joy'), knobEl=document.getElementById('knob');
let joyDrag=false;
function updateJoyKnob(){
  knobEl.style.left=(50+joyX*38)+'%'; knobEl.style.top=(50-joyY*38)+'%';
  document.getElementById('joyTxt').textContent=`P:${(joyX*P.maxDeg).toFixed(1)}° Y:${(joyY*P.maxDeg).toFixed(1)}°`;
}
function joyEvt(e){
  opt.demo=false; document.getElementById('btnDemo').classList.remove('active');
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

const keys={}; window.addEventListener('keydown',e=>keys[e.key.toLowerCase()]=true); window.addEventListener('keyup',e=>keys[e.key.toLowerCase()]=false);
const canvas=document.getElementById('gl');
canvas.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY,yaw:camYaw,pitch:camPitch};canvas.setPointerCapture(e.pointerId);});
canvas.addEventListener('pointermove',e=>{if(!drag)return;camYaw=drag.yaw-(e.clientX-drag.x)*0.008;camPitch=Math.max(-1.45,Math.min(1.48,drag.pitch+(e.clientY-drag.y)*0.008));});
canvas.addEventListener('pointerup',()=>drag=null);
canvas.addEventListener('wheel',e=>{e.preventDefault();camDist=Math.max(110,Math.min(680,camDist+e.deltaY*0.25));},{passive:false});

function draw(m,model,vp,col,unlit=false){
  gl.bindBuffer(gl.ARRAY_BUFFER,m.pb); gl.vertexAttribPointer(aPos,3,gl.FLOAT,false,0,0); gl.enableVertexAttribArray(aPos);
  gl.bindBuffer(gl.ARRAY_BUFFER,m.nb); gl.vertexAttribPointer(aNrm,3,gl.FLOAT,false,0,0); gl.enableVertexAttribArray(aNrm);
  gl.uniformMatrix4fv(uModel,false,model); gl.uniformMatrix4fv(uMVP,false,m4Mul(vp,model));
  gl.uniform4fv(uColor,col); gl.uniform1f(uUnlit,unlit?1:0); gl.drawArrays(gl.TRIANGLES,0,m.count);
}
function resize(){const d=Math.min(window.devicePixelRatio||1,2),w=canvas.clientWidth,h=canvas.clientHeight;if(canvas.width!==Math.round(w*d)||canvas.height!==Math.round(h*d)){canvas.width=Math.round(w*d);canvas.height=Math.round(h*d);}gl.viewport(0,0,canvas.width,canvas.height);}

function frame(ts){
  resize();
  if(opt.demo){
    const w=ts*0.0022;
    joyX=Math.cos(w); joyY=Math.sin(w);
    updateJoyKnob();
  } else if(!joyDrag){
    let kx=(keys['d']||keys['arrowright']?1:0)-(keys['a']||keys['arrowleft']?1:0);
    let ky=(keys['w']||keys['arrowup']?1:0)-(keys['s']||keys['arrowdown']?1:0);
    if(kx||ky){const l=Math.hypot(kx,ky);joyX=kx/l;joyY=ky/l;updateJoyKnob();}
    else if(spring&&(Math.abs(joyX)>0.001||Math.abs(joyY)>0.001)){joyX*=0.82;joyY*=0.82;if(Math.abs(joyX)<0.005)joyX=0;if(Math.abs(joyY)<0.005)joyY=0;updateJoyKnob();}
  }

  const pitchDeg = joyX * P.maxDeg;
  const yawDeg   = joyY * P.maxDeg;
  const totalTilt = Math.hypot(pitchDeg, yawDeg);
  const thDeg = P.th.openDeg + (throttle / 100.0) * (P.th.closeDeg - P.th.openDeg);
  document.getElementById('thrTxt').textContent = `${throttle.toFixed(0)}% (${thDeg.toFixed(1)}°)`;

  const M_spider = m4Rx(yawDeg * Math.PI / 180);
  const M_motor  = m4Mul(M_spider, m4Ry(-pitchDeg * Math.PI / 180));

  const eye=[camDist*Math.cos(camPitch)*Math.cos(camYaw),camDist*Math.cos(camPitch)*Math.sin(camYaw),tgtZ+camDist*Math.sin(camPitch)];
  const vp=m4Mul(m4Persp(0.65,canvas.width/Math.max(1,canvas.height),1.0,1400.0),m4Look(eye,[0,0,tgtZ],[0,0,1]));
  gl.clearColor(0,0,0,0); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.uniform3fv(uEye,eye);

  // 1. Fixed airframe, upper Cardan yoke, bearing ring & 2x 6000-2RS bearings
  draw(M.bulkhead, m4Id(), vp, [0.24,0.28,0.34,1]);
  draw(M.yoke_up,  m4Id(), vp, [0.76,0.80,0.84,1]);
  draw(M.tvc_ring, m4Id(), vp, [0.28,0.34,0.42,1]);
  draw(M.bearing1, m4Id(), vp, [0.46,0.50,0.56,1]);
  draw(M.bearing2, m4Id(), vp, [0.46,0.50,0.56,1]);

  // 2. 1-piece Cardan spider cross
  draw(M.spider, M_spider, vp, [0.88,0.64,0.16,1]);

  // 3. Full gimballing motor + nozzle + lowered collar + blunt throttle
  draw(M.yoke_lo,   M_motor, vp, [0.68,0.72,0.78,1]);
  draw(M.motor,     M_motor, vp, [0.16,0.20,0.25,1]);
  draw(M.nozzle,    M_motor, vp, [0.26,0.27,0.31,1]);
  draw(M.collar_a,  M_motor, vp, [0.82,0.64,0.24,1]);
  draw(M.collar_b,  M_motor, vp, [0.72,0.55,0.20,1]);
  draw(M.th_crown,  M_motor, vp, [0.74,0.78,0.82,1]);
  draw(M.th_crown,  m4Mul(M_motor, m4Rz(Math.PI)), vp, [0.66,0.70,0.75,1]);
  draw(M.th_saddle, M_motor, vp, [0.78,0.60,0.24,1]);
  draw(M.th_saddle, m4Mul(M_motor, m4Rz(Math.PI)), vp, [0.68,0.52,0.20,1]);

  const thIK = solveThrottleIK(thDeg);
  for(const az of [0, Math.PI]){
    const Mz = m4Mul(M_motor, m4Rz(az));
    draw(M.servo_th, Mz, vp, [0.12,0.38,0.72,1]);
    draw(M.horn_th,  m4Mul(Mz, m4Mul(m4T(P.th.sx,0,P.th.sz), m4Ry(-thIK.hornAng))), vp, [0.84,0.20,0.20,1]);
    draw(M.rod_th,   m4Mul(Mz, m4Mul(m4T(thIK.hx,0,thIK.hz), m4Ry(-thIK.rodAng))), vp, [0.85,0.88,0.92,1]);
    draw(M.paddle,   m4Mul(Mz, m4Mul(m4T(P.th.hx,0,P.th.hz), m4Ry(thDeg*Math.PI/180))), vp, [0.24,0.27,0.32,1]);
    draw(M.pin_th_h, m4Mul(Mz, m4T(P.th.hx,0,P.th.hz)), vp, [0.62,0.66,0.72,1]);
    draw(M.pin_th_p, m4Mul(Mz, m4T(thIK.px,0,thIK.pz)), vp, [0.62,0.66,0.72,1]);
    draw(M.pin_th_s, m4Mul(Mz, m4T(thIK.hx,0,thIK.hz)), vp, [0.62,0.66,0.72,1]);
  }

  // 4. 2x Free-Bearing Swivel Servo Turrets + Heavy 800N 1-DOF Flat Links + 3-Pin Collar Swivels
  const lugLocs = [[P.tvc.lugR, 0, P.tvc.collarZ], [0, P.tvc.lugR, P.tvc.collarZ]];
  const psiArr = [], hornArr = [], betaArr = [];
  for(let i=0;i<2;i++){
    const azDeg = i * 90;
    const ik = solveSwivelTurretIK(lugLocs[i], azDeg, pitchDeg, yawDeg);
    psiArr.push(ik.psiDeg); hornArr.push(ik.hornDeg); betaArr.push(ik.betaDeg);

    // Turret local -> world: Rz(az) * T(swivU, swivV, 0) * Rz(psi)
    const M_tur = m4Mul(m4Rz(azDeg*Math.PI/180), m4Mul(m4T(P.tvc.swivU, P.tvc.swivV, 0), m4Rz(ik.psi)));
    draw(M.turret,    M_tur, vp, [0.66,0.72,0.78,1]);
    draw(M.servo_tvc, M_tur, vp, [0.08,0.56,0.60,1]);
    draw(M.horn_tvc,  m4Mul(M_tur, m4Mul(m4T(P.tvc.uShaft, 0, P.tvc.zShaft), m4Ry(-ik.hornAng))), vp, [0.92,0.44,0.10,1]);
    draw(M.rod_tvc,   m4Mul(M_tur, m4Mul(m4T(ik.hu, 0, ik.hz), m4Ry(-ik.rodAng))), vp, [0.88,0.91,0.95,1]);
    draw(M.pin_m4,    m4Mul(M_tur, m4T(ik.hu, 0, ik.hz)), vp, [0.58,0.62,0.68,1]);
    draw(M.pin_m4,    m4Mul(M_tur, m4T(ik.uh, 0, ik.zh)), vp, [0.58,0.62,0.68,1]);

    // 3-Pin collar swivel assembly: M5 vertical bolt, swivel block, 1-DOF clevis fork
    const M_vpin = m4Mul(M_motor, m4Mul(m4Rz(azDeg*Math.PI/180), m4T(P.tvc.lugR, 0, P.tvc.collarZ)));
    draw(M.pin_m5_v, M_vpin, vp, [0.58,0.62,0.68,1]);
    const M_swiv = m4Mul(m4T(ik.pv[0], ik.pv[1], ik.pv[2]), m4Mul(M_motor, m4Rz(ik.alpha)));
    draw(M.swivel_blk, M_swiv, vp, [0.46,0.52,0.60,1]);
    const M_fork = m4Mul(M_swiv, m4Rx(ik.beta));
    draw(M.clevis_fork, M_fork, vp, [0.90,0.70,0.18,1]);
  }

  // 5. Outer 190mm Viewing-Window Hull
  if(opt.hull){
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
    draw(M.hull, m4Id(), vp, [0.76,0.82,0.88,0.28]);
    gl.depthMask(true); gl.disable(gl.BLEND);
  }

  // 6. Live Tilting Supersonic Exhaust Plume + Simultaneous ±Y Blunt Clamshell Spill
  const sw = interpSweep(P.sweepAvg, thDeg);
  const fBase = 275.0;
  const fNet = fBase * (sw.axPct / 100.0);
  const exDir = cardanPt([0, 0, -1], pitchDeg, yawDeg);
  const fX = -exDir[0] * fNet, fY = -exDir[1] * fNet, fZ = -exDir[2] * fNet;

  if(opt.plume){
    const pulse=0.94+0.08*Math.sin(ts*0.045);
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA,gl.ONE); gl.depthMask(false);
    if(sw.axPct > 1.5){
      const plen=(35+105*(sw.axPct/100))*pulse;
      const Pm = m4Mul(M_motor, m4Mul(m4T(0,0,P.nozZ), m4Mul(m4Ry(Math.PI), m4S(1,1,plen))));
      draw(M_PLUME, Pm, vp, [1.0,0.56,0.14,0.44*Math.min(1,sw.axPct/60)], true);
      draw(M_PLUME, m4Mul(M_motor, m4Mul(m4T(0,0,P.nozZ), m4Mul(m4Ry(Math.PI), m4S(0.55,0.55,plen*0.72)))), vp, [1.0,0.92,0.55,0.68*Math.min(1,sw.axPct/60)], true);
    }
    const jp = sw.jetPct / 100.0;
    if(jp > 0.02){
      for(const az of [Math.PI*0.5, -Math.PI*0.5]){
        const Sm = m4Mul(M_motor, m4Mul(m4Rz(az), m4Mul(m4T(6,0,P.nozZ-10.5), m4Mul(m4Ry(Math.PI/2), m4S(1.15,1.15,(18+58*jp)*pulse)))));
        draw(M_SPILL, Sm, vp, [1.0,0.52,0.12,Math.min(0.70,0.22+0.55*jp)], true);
      }
    }
    gl.depthMask(true); gl.disable(gl.BLEND);
  }

  document.getElementById('hTilt').textContent = `${pitchDeg.toFixed(1)}°, ${yawDeg.toFixed(1)}° (${totalTilt.toFixed(1)}°)`;
  document.getElementById('hPsi').textContent  = `${psiArr[0].toFixed(1)}° / ${psiArr[1].toFixed(1)}°`;
  document.getElementById('hTvcH').textContent = `${hornArr[0].toFixed(1)}° / ${hornArr[1].toFixed(1)}°`;
  document.getElementById('hBeta').textContent = `${betaArr[0].toFixed(1)}° / ${betaArr[1].toFixed(1)}°`;
  document.getElementById('hAxial').textContent = `${fZ.toFixed(1)} N (${(fZ/fBase*100).toFixed(1)}%)`;
  document.getElementById('hSide').textContent = `${fX.toFixed(1)}, ${fY.toFixed(1)} N`;
  document.getElementById('hTh').textContent = `${thDeg.toFixed(1)}° (${sw.axPct.toFixed(0)}% Open)`;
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
    "external_urls": ("http://" in html) or ("https://" in html),
}))
part = v61.build_collar_clevis_fork_local()
