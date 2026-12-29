import json
import os

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
json_path = os.path.join(root, "data", "latest_flight.json")
out_path = os.path.join(root, "media", "flight_viewer_3d.html")
os.makedirs(os.path.dirname(out_path), exist_ok=True)

with open(json_path, "r", encoding="utf-8") as f:
    data = json.load(f)

summary = data["summary"]
frames = data["frames"]

html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<title>Solid Motor VTOL 3D Replay</title>
<style>
  * {{ box-sizing: border-box; }}
  body {{ margin:0; background:#0b1016; color:#e6edf3; font-family:system-ui,-apple-system,sans-serif; overflow:hidden; display:flex; flex-direction:column; height:100vh; }}
  header {{ padding:10px 16px; background:#141b24; border-bottom:1px solid #26303c; display:flex; align-items:center; justify-content:space-between; gap:12px; }}
  header h1 {{ margin:0; font-size:15px; font-weight:700; }}
  .badge {{ font-size:11px; padding:3px 8px; border-radius:99px; font-weight:700; background:#23863633; color:#3fb950; border:1px solid #3fb95066; }}
  main {{ flex:1; position:relative; overflow:hidden; }}
  canvas {{ width:100%; height:100%; display:block; cursor:grab; }}
  canvas:active {{ cursor:grabbing; }}
  .hud {{ position:absolute; top:12px; left:12px; background:#141b24cc; border:1px solid #26303c; border-radius:10px; padding:10px 14px; font-size:12px; min-width:235px; }}
  .hud .row {{ display:flex; justify-content:space-between; margin:3px 0; }}
  .hud .lbl {{ color:#8b949e; }}
  .hud .val {{ font-variant-numeric:tabular-nums; font-weight:600; }}
  .controls {{ background:#141b24; border-top:1px solid #26303c; padding:10px 16px; display:flex; align-items:center; gap:10px; flex-wrap:wrap; }}
  button {{ background:#212936; color:#e6edf3; border:1px solid #303b49; border-radius:6px; padding:5px 10px; font-size:12px; cursor:pointer; }}
  button.active {{ border-color:#58a6ff; color:#58a6ff; }}
  input[type=range] {{ flex:1; min-width:220px; accent-color:#3fb950; }}
</style>
</head>
<body>
<header>
  <h1>AeroTech M1315W-PS / J275W — Real-Time 3D Replay (24 Hz)</h1>
  <span class="badge">{"SOFT LANDING" if summary["success"] else "CHECK LANDING"} · err {summary["position_error_m"]}m · {summary["touchdown_vz_ms"]} m/s · {summary["touchdown_tilt_deg"]}°</span>
</header>
<main>
  <canvas id="scene"></canvas>
  <div class="hud" id="hud"></div>
</main>
<div class="controls">
  <button id="btnPlay">Pause</button>
  <button id="btnReset">Restart</button>
  <button id="btnFollow" class="active">Follow Rocket</button>
  <button id="btnPad">Pad View</button>
  <button id="btnJumpStage">Apogee Flip</button>
  <button id="btnJumpLand">Landing Burn</button>
  <select id="selSpeed" style="background:#212936;color:#e6edf3;border:1px solid #303b49;border-radius:6px;padding:4px 6px;font-size:12px;">
    <option value="0.25">0.25×</option>
    <option value="0.5">0.5×</option>
    <option value="1" selected>1× (Real-Time)</option>
    <option value="2">2×</option>
    <option value="5">5×</option>
  </select>
  <input id="scrubber" type="range" min="0" max="{len(frames)-1}" value="0" />
  <span id="timeTxt" style="font-variant-numeric:tabular-nums;font-size:12px;min-width:72px;">0.00 / {summary["flight_time_s"]}s</span>
</div>
<script>
const frames = {json.dumps(frames)};
const S = {json.dumps(summary)};
const canvas = document.getElementById('scene');
const ctx = canvas.getContext('2d');
const scrubber = document.getElementById('scrubber');
let idx = 0, playing = true, speed = 1.0, follow = true;
let camYaw = 0.65, camPitch = 0.22, camDist = 11.0, drag = null;

function resize() {{
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}}
window.addEventListener('resize', resize); resize();
canvas.addEventListener('mousedown', e => drag = {{ x:e.clientX, y:e.clientY, yaw:camYaw, pitch:camPitch }});
window.addEventListener('mouseup', () => drag = null);
window.addEventListener('mousemove', e => {{
  if (!drag) return;
  camYaw = drag.yaw + (e.clientX - drag.x) * 0.007;
  camPitch = Math.max(-0.2, Math.min(1.4, drag.pitch + (e.clientY - drag.y) * 0.007));
}});
canvas.addEventListener('wheel', e => {{
  e.preventDefault();
  camDist = Math.max(2.5, Math.min(200, camDist * (e.deltaY > 0 ? 1.12 : 0.89)));
}}, {{ passive:false }});

document.getElementById('btnPlay').onclick = function() {{ playing = !playing; this.textContent = playing ? 'Pause' : 'Play'; }};
document.getElementById('btnReset').onclick = () => {{ idx = 0; playing = true; document.getElementById('btnPlay').textContent = 'Pause'; }};
document.getElementById('btnFollow').onclick = function() {{ follow = true; camDist = 10.5; this.classList.add('active'); document.getElementById('btnPad').classList.remove('active'); }};
document.getElementById('btnPad').onclick = function() {{ follow = false; camDist = 18; camPitch = 0.24; this.classList.add('active'); document.getElementById('btnFollow').classList.remove('active'); }};
document.getElementById('btnJumpStage').onclick = () => {{ idx = Math.max(0, frames.findIndex(f => f.t >= S.stage_time_s - 0.5)); }};
document.getElementById('btnJumpLand').onclick = () => {{ idx = Math.max(0, frames.findIndex(f => f.t >= S.m2_ignite_time_s - 0.5)); }};
document.getElementById('selSpeed').onchange = e => speed = parseFloat(e.target.value);
scrubber.oninput = e => {{ idx = parseInt(e.target.value, 10); }};

function qRot(q, v) {{
  const [w,x,y,z] = q, [vx,vy,vz] = v;
  const tx = 2*(y*vz - z*vy), ty = 2*(z*vx - x*vz), tz = 2*(x*vy - y*vx);
  return [vx + w*tx + y*tz - z*ty, vy + w*ty + z*tx - x*tz, vz + w*tz + x*ty - y*tx];
}}
function proj(p, tgt) {{
  const rx = p[0]-tgt[0], ry = p[1]-tgt[1], rz = p[2]-tgt[2];
  const cy = Math.cos(camYaw), sy = Math.sin(camYaw), cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const x1 = rx*cy - ry*sy, y1 = rx*sy + ry*cy;
  const depth = y1*cp - rz*sp + camDist, up = y1*sp + rz*cp;
  if (depth <= 0.2) return null;
  const f = Math.min(canvas.clientWidth, canvas.clientHeight) * 0.85;
  return {{ x: canvas.clientWidth*0.5 + (x1/depth)*f, y: canvas.clientHeight*0.52 - (up/depth)*f }};
}}
function line(a, b, tgt, col, w=1.5) {{
  const p1 = proj(a, tgt), p2 = proj(b, tgt);
  if (!p1 || !p2) return;
  ctx.strokeStyle = col; ctx.lineWidth = w;
  ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
}}
const vAdd = (a,b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]];
const pCol = {{
  LAUNCH:'#f97316', COAST_ASCENT:'#94a3b8', DESCENT_FLIP:'#eab308',
  DESCENT_GLIDE:'#38bdf8', LANDING_HOVERSLAM:'#4ade80', LANDING_MICRO_HOVER:'#22d3ee',
  LANDING_CUTOFF_SETTLE:'#f43f5e', LANDED:'#3fb950'
}};

function draw() {{
  const w = canvas.clientWidth, h = canvas.clientHeight;
  ctx.fillStyle = '#0e1722'; ctx.fillRect(0, 0, w, h);
  const fi = Math.min(Math.floor(idx), frames.length - 1);
  const fr = frames[fi];
  const tgt = follow ? [fr.pos[0], fr.pos[1], Math.max(1.2, fr.pos[2])] : [0, 0, 1.4];

  for (let g=-12; g<=12; g+=2) {{
    line([g,-12,0],[g,12,0],tgt,g===0?'#2f3d4d':'#1c2530',1);
    line([-12,g,0],[12,g,0],tgt,g===0?'#2f3d4d':'#1c2530',1);
  }}
  [1.0, 2.5, 5.0].forEach((r, ri) => {{
    ctx.strokeStyle = ri < 2 ? '#3fb950aa' : '#94a3b855'; ctx.lineWidth = ri===0?2.2:1.2;
    ctx.beginPath(); let ok=false;
    for (let k=0; k<=40; k++) {{
      const a = k/40*Math.PI*2, p = proj([Math.cos(a)*r, Math.sin(a)*r, 0.005], tgt);
      if (p) {{ if (!ok) {{ ctx.moveTo(p.x,p.y); ok=true; }} else ctx.lineTo(p.x,p.y); }}
    }}
    ctx.stroke();
  }});

  const pAft = vAdd(fr.pos, qRot(fr.q, [0, 0, 0.0 - fr.z_cg]));
  const pTop = vAdd(fr.pos, qRot(fr.q, [0, 0, 2.05 - fr.z_cg]));
  line(pAft, pTop, tgt, '#e2e8f0', 9);
  if (!fr.fairing) {{
    line(pTop, vAdd(fr.pos, qRot(fr.q, [0, 0, 2.85 - fr.z_cg])), tgt, '#cbd5e188', 5);
  }} else {{
    line(fr.fairing.pos, vAdd(fr.fairing.pos, qRot(fr.fairing.q, [0, 0, 0.8])), tgt, '#cbd5e1', 4);
  }}
  if (fr.m1_case) {{
    line(fr.m1_case.pos, vAdd(fr.m1_case.pos, qRot(fr.m1_case.q, [0, 0, 0.76])), tgt, '#ef4444', 5);
  }}
  const lr = fr.leg_deg * Math.PI / 180;
  [0, Math.PI/2, Math.PI, 3*Math.PI/2].forEach(a => {{
    const h0 = [0.084*Math.cos(a), 0.084*Math.sin(a), 2.04 - fr.z_cg];
    const rt = 0.084 + 0.52*Math.sin(lr), zt = 2.04 + 0.52*Math.cos(lr) - fr.z_cg;
    line(vAdd(fr.pos, qRot(fr.q, h0)), vAdd(fr.pos, qRot(fr.q, [rt*Math.cos(a), rt*Math.sin(a), zt])), tgt, '#94a3b8', 2.6);
  }});
  if (fr.f_m1 > 5) line(pAft, vAdd(fr.pos, qRot(fr.q, [0, 0, -0.05 - fr.z_cg - fr.f_m1/900])), tgt, '#fb923c', 7);
  if (fr.f_m2_raw > 5 && fr.state !== 'LANDED' && Math.abs(fr.f_m2_eff[2]) > 5) {{
    const eff = fr.f_m2_eff;
    line(pTop, vAdd(fr.pos, qRot(fr.q, [-eff[0]/120, -eff[1]/120, 2.07 - fr.z_cg + Math.abs(eff[2])/180])), tgt, '#fde047', 6);
  }}
  if (fr.sensor_agl !== null && fr.sensor_agl < 15.0) {{
    const pS = vAdd(fr.pos, qRot(fr.q, [0, 0, 2.05 - fr.z_cg]));
    line(pS, [pS[0], pS[1], 0], tgt, '#ef4444aa', 1.2);
  }}
  const errXY = Math.hypot(fr.pos[0], fr.pos[1]);
  const sensTxt = fr.sensor_agl !== null ? (fr.sensor_agl < 2 ? (fr.sensor_agl*100).toFixed(1)+' cm' : fr.sensor_agl.toFixed(2)+' m') : 'OUT OF RANGE';
  document.getElementById('hud').innerHTML = `
    <div class="row"><span class="lbl">Phase</span><span class="val" style="color:${{pCol[fr.state]}}">${{fr.state}}</span></div>
    <div class="row"><span class="lbl">Footpad AGL</span><span class="val">${{fr.h_foot_agl < 2 ? (fr.h_foot_agl*100).toFixed(1)+' cm' : fr.h_foot_agl.toFixed(2)+' m'}}</span></div>
    <div class="row"><span class="lbl">Laser Sensor</span><span class="val">${{sensTxt}}</span></div>
    <div class="row"><span class="lbl">Vert. Speed</span><span class="val">${{fr.vel[2].toFixed(2)}} m/s</span></div>
    <div class="row"><span class="lbl">Pad Error</span><span class="val">${{errXY.toFixed(2)}} m</span></div>
    <div class="row"><span class="lbl">Leg Angle</span><span class="val">${{fr.leg_deg.toFixed(1)}}°</span></div>
    <div class="row"><span class="lbl">Paddles (deg)</span><span class="val">${{fr.paddles.map(v=>Math.round(v)).join(',')}}</span></div>
    <div class="row"><span class="lbl">M2 Raw / Axial</span><span class="val">${{fr.f_m2_raw.toFixed(0)}} / ${{Math.abs(fr.f_m2_eff[2]).toFixed(0)}} N</span></div>
  `;
  scrubber.value = fi;
  document.getElementById('timeTxt').textContent = `${{fr.t.toFixed(2)}} / ${{S.flight_time_s}}s`;
}}
let last = performance.now();
function tick(now) {{
  const dt = (now - last) / 1000; last = now;
  if (playing) idx = Math.min(frames.length - 1, idx + dt * 24 * speed);
  draw(); requestAnimationFrame(tick);
}}
requestAnimationFrame(tick);
</script>
</body>
</html>
"""
with open(out_path, "w", encoding="utf-8") as f:
    f.write(html)
print("Saved", out_path)
