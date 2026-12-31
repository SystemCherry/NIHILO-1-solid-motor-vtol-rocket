import base64
import json
import math
import os
import sys
import numpy as np
from build123d import *

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_HTML = os.path.join(ROOT, "media", "vesper_tvc_v6_2_joystick_sim.html")
os.makedirs(os.path.dirname(OUT_HTML), exist_ok=True)

if os.path.join(ROOT, "sim") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "sim"))

import build_vesper_tvc_v6_2_cad as v62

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
    "hull":       shape_to_b64_mesh(v62.build_hull_viewing_window(), tol=0.30),
    "bulkhead":   shape_to_b64_mesh(v62.build_thrust_bulkhead(), tol=0.22),
    "yoke_up":    shape_to_b64_mesh(v62.build_cardan_upper_yoke(), tol=0.14),
    "spider":     shape_to_b64_mesh(v62.build_cardan_spider(), tol=0.14),
    "yoke_lo":    shape_to_b64_mesh(v62.build_cardan_lower_yoke(), tol=0.14),
    "tvc_ring":   shape_to_b64_mesh(v62.build_tvc_fixed_ring(), tol=0.22),
    "bracket":    shape_to_b64_mesh(v62.build_fixed_servo_bracket_local(), tol=0.16),
    "servo_tvc":  shape_to_b64_mesh(v62.build_fixed_tvc_servo_local(), tol=0.18),
    "horn_tvc":   shape_to_b64_mesh(v62.build_double_shear_heim_horn_local(), tol=0.14),
    "heim_ball":  shape_to_b64_mesh(v62.build_heim_ball_with_spacers_local(), tol=0.14),
    "heim_rod":   shape_to_b64_mesh(v62.build_heim_turnbuckle_rod_local(), tol=0.16),
    "motor":      shape_to_b64_mesh(v62.build_full_rms54_motor(), tol=0.22),
    "nozzle":     shape_to_b64_mesh(v62.build_nozzle_local(), tol=0.15),
    "collar_a":   shape_to_b64_mesh(v62.build_tvc_gimbal_collar_half(True), tol=0.16),
    "collar_b":   shape_to_b64_mesh(v62.build_tvc_gimbal_collar_half(False), tol=0.16),
    "th_crown":   shape_to_b64_mesh(v62.build_throttle_crown_half(), tol=0.16),
    "th_saddle":  shape_to_b64_mesh(v62.build_throttle_saddle_half(), tol=0.18),
    "servo_th":   shape_to_b64_mesh(v62.build_servo_box(
        v62.TH_SERVO_X_MIN, v62.TH_SERVO_THICK_X, v62.TH_SERVO_Y_MIN, v62.TH_SERVO_H_Y,
        v62.TH_SERVO_Z_BOT, v62.TH_SERVO_LEN_Z, v62.TH_SHAFT_X, v62.TH_SHAFT_Z,
        v62.COL_TH_SERVO, "sth", 0.0,
    ), tol=0.20),
    "horn_th":    shape_to_b64_mesh(build_local_bar(v62.TH_HORN_R, 7.6, 3.0, v62.LINK_PIN_R, -4.2), tol=0.14),
    "rod_th":     shape_to_b64_mesh(build_local_bar(v62.TH_ROD_LEN, 6.2, v62.TH_ROD_THICK, v62.LINK_PIN_R, 0.0), tol=0.14),
    "paddle":     shape_to_b64_mesh(v62.build_blunt_throttle_paddle_local(), tol=0.14),
    "pin_th_h":   shape_to_b64_mesh(build_local_pin_y(v62.HINGE_PIN_R, 16.4, 0.0), tol=0.14),
    "pin_th_p":   shape_to_b64_mesh(build_local_pin_y(v62.LINK_PIN_R, 16.0, 0.0), tol=0.14),
    "pin_th_s":   shape_to_b64_mesh(build_local_pin_y(v62.LINK_PIN_R, 8.2, -1.9), tol=0.14),
    "bolt_m5":    shape_to_b64_mesh(build_local_pin_y(v62.TVC_BOLT_R, 17.6, 0.0), tol=0.14),
}

params = {
    "maxDeg": v62.TVC_MAX_DEG,
    "nozZ": v62.NOZZLE_EXIT_Z,
    "tvc": {
        "collarZ": v62.TVC_COLLAR_Z,
        "lugR": v62.TVC_LUG_R,
        "uShaft": v62.TVC_U_SHAFT,
        "zShaft": v62.TVC_SHAFT_Z,
        "hornR": v62.TVC_HORN_R,
        "hornTh0Deg": v62.TVC_HORN_TH0_DEG,
        "rodLen": round(v62.TVC_ROD_LEN, 6),
    },
    "th": {
        "hx": v62.TH_HINGE_X, "hz": v62.TH_HINGE_Z,
        "pdx": round(v62.PIN_T_DX, 6), "pdz": round(v62.PIN_T_DZ, 6),
        "sx": v62.TH_SHAFT_X, "sz": v62.TH_SHAFT_Z,
        "hornR": v62.TH_HORN_R, "rodLen": v62.TH_ROD_LEN,
        "openDeg": v62.THROTTLE_OPEN_DEG, "closeDeg": v62.THROTTLE_CLOSE_DEG,
    },
    "sweepAvg": analysis["tvc_sweep_avg_275N"],
}

html = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>VESPER TVC v6.2 — Fixed-Servo M5 Heim-Joint Cardan Gimbal Joystick Sim</title>
<style>
  * { box-sizing: border-box; user-select: none; }
  html, body { margin:0; height:100%; background:#0a0f16; color:#e6edf3; font-family:system-ui,-apple-system,Segoe UI,sans-serif; overflow:hidden; }
  .app { display:grid; grid-template-columns: 1fr 350px; height:100vh; }
  .view { position:relative; overflow:hidden; background:radial-gradient(circle at 50% 45%, #172334 0%, #090d14 78%); }
  canvas { width:100%; height:100%; display:block; cursor:grab; }
  canvas:active { cursor:grabbing; }
  .topbar { position:absolute; top:12px; left:14px; right:14px; display:flex; justify-content:space-between; align-items:center; pointer-events:none; gap:10px; }
  .title-card { background:#101722cc; border:1px solid #283546; border-radius:10px; padding:8px 13px; backdrop-filter:blur(6px); }
  .title-card h1 { margin:0; font-size:14px; font-weight:700; }
  .title-card p { margin:2px 0 0; font-size:11px; color:#91a0b3; }
  .badge { background:#23863626; border:1px solid #3fb95066; color:#58e6a0; font-size:11px; font-weight:700; padding:4px 10px; border-radius:99px; white-space:nowrap; }
  .hud { position:absolute; left:14px; bottom:14px; background:#0e1520d9; border:1px solid #283546; border-radius:10px; padding:10px 13px; min-width:330px; font-size:11.2px; pointer-events:none; }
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
        <h1>VESPER TVC v6.2 — Fixed-Servo M5 Heim-Joint Cardan Gimbal</h1>
        <p>Rigidly Bolted AGFRC A50BHL · M5 High-Misalignment Steel Heim Pushrods (L=85.45 mm) · Lowered -162 mm Collar · Simultaneous Blunt Throttle</p>
      </div>
      <div class="badge">5,700 N HEIM · ±24° RATED</div>
    </div>
    <div class="hud">
      <div class="grid">
        <span class="lbl">Gimbal Tilt (Pitch, Yaw)</span><span class="val teal" id="hTilt">0.0°, 0.0° (0.0°)</span>
        <span class="lbl">Fixed Servo Δ (S1 / S2)</span><span class="val warn" id="hDelta">0.0° / 0.0°</span>
        <span class="lbl">PWM Pulse Width (S1 / S2)</span><span class="val teal" id="hPwm">1500 / 1500 µs</span>
        <span class="lbl">M5 Heim Misalign (S1 / S2)</span><span class="val hi" id="hHeim">0.0° / 0.0° (max ±24°)</span>
        <span class="lbl">Axial Thrust (Fz, K185W 275 N ref)</span><span class="val hi" id="hAxial">275.0 N (100.0%)</span>
        <span class="lbl">Side Force (Fx, Fy)</span><span class="val" id="hSide">0.0, 0.0 N</span>
        <span class="lbl">Blunt Throttle Jaws</span><span class="val warn" id="hTh">-20.0° (100% Open)</span>
      </div>
    </div>
    <div class="cam-bar">
      <button onclick="setCam(0.82,0.18,415,-135)">Full Bay</button>
      <button onclick="setCam(0.55,0.14,205,-105)">Heim Pushrod Close-Up</button>
      <button onclick="setCam(0.78,0.12,195,-20)">Cardan &amp; Fixed Ring</button>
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
      <h2><span>v6.2 Fixed-Servo M5 Heim Load Path</span></h2>
      <div style="font-size:10.5px;color:#9eb0c6;line-height:1.48;">
        • <b>Rigidly Bolted HV Servos:</b> 2× AGFRC A50BHL bolted to CNC 7075-T6 brackets on the 8 mm upper ring (Z = -40..-32 mm). Zero swivel-bearing kick, zero flop under 20 G ascent.<br/>
        • <b>M5 High-Misalignment Heim Rods:</b> FK JMXL5T / Aurora AM-M5 class (5,700 N static), Ø7.4 mm 4130 chromoly turnbuckle (L = 85.45 mm). Peak misalignment <b>15.3°</b> vs ±24° rated.<br/>
        • <b>Lowered -162 mm Collar:</b> Double-shear M5 clevis lugs (r = 40 mm), <b>20.7 N·m</b>/axis stall torque, simultaneous 2-jaw blunt ceramic throttle (-20°..+58°).<br/>
        • <b>Exact Firmware IK:</b> Uses the same closed-form 3D sphere-circle intersection as <code>kinematics_v62.hpp</code> on the ESP32-S3.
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

function vNorm(a){const l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];}
function vCross(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}
function rotY(v,deg){const a=deg*Math.PI/180,c=Math.cos(a),s=Math.sin(a);return [v[0]*c+v[2]*s,v[1],-v[0]*s+v[2]*c];}
function rotX(v,deg){const a=deg*Math.PI/180,c=Math.cos(a),s=Math.sin(a);return [v[0],v[1]*c-v[2]*s,v[1]*s+v[2]*c];}
function rotZ(v,deg){const a=deg*Math.PI/180,c=Math.cos(a),s=Math.sin(a);return [v[0]*c-v[1]*s,v[0]*s+v[1]*c,v[2]];}
function cardanPt(v,p,y){return rotX(rotY(v,-p),y);}

// Exact column-major 4x4 basis matching Build123d orient_rod_between_points()
function m4RodBetween(p1, p2, refY){
  const vx = vNorm([p2[0]-p1[0], p2[1]-p1[1], p2[2]-p1[2]]);
  const ry = vNorm(refY);
  let vz = vCross(vx, ry);
  if (Math.hypot(vz[0],vz[1],vz[2]) < 1e-5) vz = vCross(vx, [0,0,1]);
  vz = vNorm(vz);
  const vy = vNorm(vCross(vz, vx));
  return new Float32Array([
    vx[0], vx[1], vx[2], 0,
    vy[0], vy[1], vy[2], 0,
    vz[0], vz[1], vz[2], 0,
    p1[0], p1[1], p1[2], 1
  ]);
}

// Exact closed-form 3D sphere-circle intersection matching kinematics_v62.hpp & build_vesper_tvc_v6_2_cad.py
function solveFixedHeimIK(lugLoc, azDeg, pitchDeg, yawDeg){
  const pcW = cardanPt(lugLoc, pitchDeg, yawDeg);
  const [uc, vc, zc] = rotZ(pcW, -azDeg);

  const heimDeg = Math.asin(Math.max(-1, Math.min(1, Math.abs(vc) / P.tvc.rodLen))) * 180 / Math.PI;
  const lProj = Math.sqrt(Math.max(1.0, P.tvc.rodLen*P.tvc.rodLen - vc*vc));

  const du = uc - P.tvc.uShaft;
  const dz = zc - P.tvc.zShaft;
  const d  = Math.hypot(du, dz);
  const raw = Math.max(-1, Math.min(1, (P.tvc.hornR*P.tvc.hornR - lProj*lProj + d*d) / (2 * P.tvc.hornR * d)));
  const base = Math.atan2(dz, du);
  const delta = Math.acos(raw);

  let bestTh = P.tvc.hornTh0Deg, bestDiff = 1e9;
  for (const sgn of [-1, 1]) {
    const th = (base + sgn * delta) * 180 / Math.PI;
    const diff = (((th - P.tvc.hornTh0Deg + 180) % 360) + 360) % 360 - 180;
    if (Math.abs(diff) < Math.abs(bestDiff)) {
      bestDiff = diff;
      bestTh = P.tvc.hornTh0Deg + diff;
    }
  }
  const hr = bestTh * Math.PI / 180;
  const uh = P.tvc.uShaft + P.tvc.hornR * Math.cos(hr);
  const zh = P.tvc.zShaft + P.tvc.hornR * Math.sin(hr);
  const phW = rotZ([uh, 0, zh], azDeg);
  return {phW, pcW, uh, zh, hornRad: hr, hornDeg: bestTh, hornDeltaDeg: bestDiff, heimDeg};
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
      return {axPct:a.axial_pct+(b.axial_pct-a.axial_pct)*t,jetPct:a.jet_intercepted_pct+(b.jet_intercepted_pct-a.jet_intercepted_pct)*t};
    }
  }
  const l=arr[arr.length-1]; return {axPct:l.axial_pct,jetPct:l.jet_intercepted_pct};
}

const opt={hull:true,plume:true,demo:false};
let joyX=0,joyY=0,throttle=0,spring=true;
let camYaw=0.82, camPitch=0.18, camDist=415, tgtZ=-135, drag=null;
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

  // 1. Fixed airframe, upper Cardan yoke & rigid upper TVC structural ring (Z = -40..-32 mm)
  draw(M.bulkhead, m4Id(), vp, [0.24,0.28,0.34,1]);
  draw(M.yoke_up,  m4Id(), vp, [0.76,0.80,0.84,1]);
  draw(M.tvc_ring, m4Id(), vp, [0.28,0.34,0.42,1]);

  // 2. 1-piece Cardan spider cross
  draw(M.spider, M_spider, vp, [0.88,0.64,0.16,1]);

  // 3. Full gimballing motor + nozzle + lowered -162 mm collar + blunt 2-jaw throttle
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

  // 4. 2x Rigidly Bolted Fixed HV Servos + Double-Shear CNC Horns + M5 Steel Heim Turnbuckle Rods
  const lugLocs = [[P.tvc.lugR, 0, P.tvc.collarZ], [0, P.tvc.lugR, P.tvc.collarZ]];
  const deltaArr = [], heimArr = [];
  for(let i=0;i<2;i++){
    const azDeg = i * 90;
    const M_az = m4Rz(azDeg * Math.PI / 180);
    const ik = solveFixedHeimIK(lugLocs[i], azDeg, pitchDeg, yawDeg);
    deltaArr.push(ik.hornDeltaDeg);
    heimArr.push(ik.heimDeg);

    // Rigid fixed bracket & servo bolted to upper ring
    draw(M.bracket,   M_az, vp, [0.62,0.68,0.74,1]);
    draw(M.servo_tvc, M_az, vp, [0.08,0.56,0.60,1]);

    // Fixed-servo double-shear CNC orange horn + M5 bolt + Heim ball/spacers
    draw(M.horn_tvc,  m4Mul(M_az, m4Mul(m4T(P.tvc.uShaft, 0, P.tvc.zShaft), m4Ry(-ik.hornRad))), vp, [0.92,0.44,0.10,1]);
    draw(M.heim_ball, m4Mul(M_az, m4T(ik.uh, 0, ik.zh)), vp, [0.84,0.87,0.90,1]);
    draw(M.bolt_m5,   m4Mul(M_az, m4T(ik.uh, 0, ik.zh)), vp, [0.55,0.59,0.65,1]);

    // Lower M5 Heim ball/spacers & double-shear M5 bolt riding on moving collar lug
    const M_colLug = m4Mul(M_motor, m4Mul(M_az, m4T(P.tvc.lugR, 0, P.tvc.collarZ)));
    draw(M.heim_ball, M_colLug, vp, [0.84,0.87,0.90,1]);
    draw(M.bolt_m5,   M_colLug, vp, [0.55,0.59,0.65,1]);

    // M5 forged steel Heim-joint turnbuckle rod connecting P_horn -> P_collar in exact 3D!
    const refY = rotZ([0, 1, 0], azDeg);
    const M_rod = m4RodBetween(ik.phW, ik.pcW, refY);
    draw(M.heim_rod, M_rod, vp, [0.36,0.41,0.48,1]);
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

  const pwm1 = Math.round(1500 + deltaArr[0] * 10.0);
  const pwm2 = Math.round(1500 + deltaArr[1] * 10.0);
  document.getElementById('hTilt').textContent  = `${pitchDeg.toFixed(1)}°, ${yawDeg.toFixed(1)}° (${totalTilt.toFixed(1)}°)`;
  document.getElementById('hDelta').textContent = `${deltaArr[0] >= 0 ? '+' : ''}${deltaArr[0].toFixed(1)}° / ${deltaArr[1] >= 0 ? '+' : ''}${deltaArr[1].toFixed(1)}°`;
  document.getElementById('hPwm').textContent   = `${pwm1} / ${pwm2} µs`;
  document.getElementById('hHeim').textContent  = `${heimArr[0].toFixed(1)}° / ${heimArr[1].toFixed(1)}° (max ±24°)`;
  document.getElementById('hAxial').textContent = `${fZ.toFixed(1)} N (${(fZ/fBase*100).toFixed(1)}%)`;
  document.getElementById('hSide').textContent  = `${fX.toFixed(1)}, ${fY.toFixed(1)} N`;
  document.getElementById('hTh').textContent    = `${thDeg.toFixed(1)}° (${sw.axPct.toFixed(0)}% Open)`;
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
