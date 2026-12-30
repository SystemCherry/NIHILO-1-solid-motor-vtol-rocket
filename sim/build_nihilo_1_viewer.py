import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FLIGHT_PATH = os.path.join(ROOT, "data", "nihilo_1_flight.json")
MC_PATH = os.path.join(ROOT, "data", "nihilo_1_monte_carlo.json")
OUT_HTML = os.path.join(ROOT, "media", "nihilo_1_flight_viewer_3d.html")

with open(FLIGHT_PATH, "r", encoding="utf-8") as f:
    flight = json.load(f)
with open(MC_PATH, "r", encoding="utf-8") as f:
    mc = json.load(f)

summ = flight["summary"]
# Compact keyframed telemetry (keep every 2nd frame during calm glide, EVERY frame during ascent/flip/hoverslam!)
raw_frames = flight["frames"]
compact = []
for i, fr in enumerate(raw_frames):
    st = fr["state"]
    if st in ("LAUNCH", "APOGEE_STAGE_FLIP", "HOVERSLAM_PID", "TERMINAL_HOVER_SETTLE", "BLEED_SHUTOFF_SETTLE", "LANDED") or (i % 2 == 0) or (i == len(raw_frames) - 1):
        compact.append({
            "t": fr["t"], "st": st, "p": fr["pos"], "v": fr["vel"], "q": fr["q"],
            "m": fr["mach"], "f1": fr["f_m1"], "f2r": fr["f_m2_raw"], "f2a": fr["f_m2_actual"],
            "thr": fr["throttle_pct"], "bld": fr["bleed_pct"], "tvc": fr["tvc_deg"],
            "fl": fr["flaps"], "w": fr["wind"], "leg": fr["leg_deg"], "hf": fr["h_foot_agl"],
            "fa": None if fr["fairing"] is None else fr["fairing"]["pos"],
            "b1": None if fr["m1_case"] is None else fr["m1_case"]["pos"],
        })

payload = json.dumps({"summary": summ, "mc": mc, "frames": compact}, separators=(",", ":"))

html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>NIHILO-1 — Offline 3D Isolated 6-DOF Flight &amp; PID/LQR Landing Replay</title>
<style>
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{ background: #070b14; color: #e2e8f0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; overflow: hidden; height: 100vh; display: flex; flex-direction: column; }}
  header {{ background: #0f172a; border-bottom: 1px solid #1e293b; padding: 10px 18px; display: flex; justify-content: space-between; align-items: center; gap: 14px; flex-wrap: wrap; }}
  .title {{ font-size: 16px; font-weight: 700; letter-spacing: 0.4px; color: #f8fafc; }}
  .subtitle {{ font-size: 11.5px; color: #94a3b8; margin-top: 2px; }}
  .badge {{ display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 600; background: #14532d; color: #86efac; border: 1px solid #22c55e55; margin-left: 8px; }}
  main {{ flex: 1; display: grid; grid-template-columns: 1fr 330px; min-height: 0; }}
  #viewport-wrap {{ position: relative; background: radial-gradient(circle at 50% 35%, #111c33 0%, #070b14 80%); overflow: hidden; }}
  canvas#scene {{ width: 100%; height: 100%; display: block; cursor: grab; }}
  canvas#scene:active {{ cursor: grabbing; }}
  .cam-bar {{ position: absolute; top: 12px; left: 12px; display: flex; gap: 6px; flex-wrap: wrap; z-index: 5; }}
  .btn {{ background: #1e293b; color: #e2e8f0; border: 1px solid #334155; padding: 5px 10px; border-radius: 6px; font-size: 11.5px; font-weight: 600; cursor: pointer; transition: 0.15s; }}
  .btn:hover {{ background: #334155; }}
  .btn.active {{ background: #0284c7; border-color: #38bdf8; color: #fff; }}
  .btn.jump {{ background: #172554; border-color: #3b82f6; color: #bfdbfe; }}
  .btn.jump:hover {{ background: #1e3a8a; }}
  .phase-pill {{ position: absolute; top: 12px; right: 12px; padding: 6px 12px; border-radius: 8px; font-weight: 700; font-size: 12.5px; letter-spacing: 0.6px; background: #0f172ad9; border: 1px solid #38bdf8; color: #38bdf8; z-index: 5; }}
  .hint {{ position: absolute; bottom: 10px; left: 14px; font-size: 11px; color: #64748b; pointer-events: none; }}
  aside {{ background: #0b1120; border-left: 1px solid #1e293b; padding: 12px 14px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }}
  .card {{ background: #111827; border: 1px solid #1e293b; border-radius: 8px; padding: 10px; }}
  .card h3 {{ font-size: 11px; text-transform: uppercase; letter-spacing: 0.8px; color: #94a3b8; margin-bottom: 7px; display: flex; justify-content: space-between; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 6px 10px; font-size: 12px; }}
  .kv {{ display: flex; justify-content: space-between; border-bottom: 1px solid #1f2937; padding-bottom: 3px; }}
  .k {{ color: #94a3b8; }}
  .v {{ font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-weight: 600; color: #f8fafc; }}
  .v.green {{ color: #4ade80; }}
  .v.amber {{ color: #fbbf24; }}
  .v.rose {{ color: #fb7185; }}
  .v.sky {{ color: #38bdf8; }}
  .bar-wrap {{ height: 7px; background: #1e293b; border-radius: 4px; overflow: hidden; margin-top: 3px; }}
  .bar {{ height: 100%; background: #38bdf8; transition: width 0.05s linear; }}
  .bar.bleed {{ background: #f43f5e; }}
  .bar.green {{ background: #22c55e; }}
  footer {{ background: #0f172a; border-top: 1px solid #1e293b; padding: 9px 16px; display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }}
  input[type=range] {{ flex: 1; min-width: 180px; accent-color: #38bdf8; }}
  .time-lbl {{ font-family: ui-monospace, monospace; font-size: 12.5px; min-width: 105px; color: #cbd5e1; }}
  canvas#minimap {{ width: 100%; height: 138px; background: #070b14; border-radius: 6px; border: 1px solid #1e293b; display: block; }}
</style>
</head>
<body>
<header>
  <div>
    <div class="title">NIHILO-1 — 3D Isolated 6-DOF Flight &amp; PID/LQR Landing Replay <span class="badge">10/10 UPRIGHT • 100% OFFLINE</span></div>
    <div class="subtitle">N2000W Ascent (3,612 m AGL, 898 m Downrange, Mach 1.05) &rarr; Aero Wing-Flap Glide Return &rarr; K185W + v6.1 800N Gimbal + 18–20% Bleed-Aware Touchdown</div>
  </div>
  <div style="display:flex;gap:6px;flex-wrap:wrap;">
    <button class="btn jump" data-jump="LAUNCH">Launch</button>
    <button class="btn jump" data-jump="APOGEE_STAGE_FLIP">Apogee Flip</button>
    <button class="btn jump" data-jump="AERO_GLIDE_RETURN">Aero Glide</button>
    <button class="btn jump" data-jump="HOVERSLAM_PID">K185W Burn</button>
    <button class="btn jump" data-jump="BLEED_SHUTOFF_SETTLE">Bleed Shutoff</button>
  </div>
</header>

<main>
  <div id="viewport-wrap">
    <div class="cam-bar">
      <button class="btn active" data-cam="follow">Follow Rocket</button>
      <button class="btn" data-cam="pad">Pad Close-Up</button>
      <button class="btn" data-cam="overview">Full 3.6 km Arc</button>
      <button class="btn" data-cam="chase">Terminal Chase</button>
    </div>
    <div class="phase-pill" id="phasePill">LAUNCH</div>
    <canvas id="scene"></canvas>
    <div class="hint">Drag to orbit &bull; Scroll to zoom &bull; Space: Play/Pause &bull; 100% Offline Pure Canvas 3D</div>
  </div>

  <aside>
    <div class="card">
      <h3><span>Onboard Sensors (MCU View)</span><span style="color:#38bdf8;">100 Hz</span></h3>
      <div class="grid2">
        <div class="kv"><span class="k">AGL</span><span class="v sky" id="vAlt">0.0 m</span></div>
        <div class="kv"><span class="k">Foot h</span><span class="v sky" id="vFoot">0.00 m</span></div>
        <div class="kv"><span class="k">Pad Dist</span><span class="v" id="vDist">0.0 m</span></div>
        <div class="kv"><span class="k">Mach</span><span class="v amber" id="vMach">0.00</span></div>
        <div class="kv"><span class="k">Vz</span><span class="v" id="vVz">0.0 m/s</span></div>
        <div class="kv"><span class="k">Vhoriz</span><span class="v" id="vVh">0.0 m/s</span></div>
        <div class="kv"><span class="k">Tilt</span><span class="v green" id="vTilt">0.0&deg;</span></div>
        <div class="kv"><span class="k">Legs</span><span class="v" id="vLeg">-5.5&deg;</span></div>
      </div>
    </div>

    <div class="card">
      <h3><span>v6.1 Gimbal &amp; Aero Wing Flaps</span><span style="color:#f97316;">800N Bay</span></h3>
      <div class="grid2">
        <div class="kv"><span class="k">Gimbal P</span><span class="v sky" id="vTvcP">0.0&deg;</span></div>
        <div class="kv"><span class="k">Gimbal Y</span><span class="v sky" id="vTvcY">0.0&deg;</span></div>
        <div class="kv"><span class="k">Flap X</span><span class="v amber" id="vFlX">0.0&deg;</span></div>
        <div class="kv"><span class="k">Flap Y</span><span class="v amber" id="vFlY">0.0&deg;</span></div>
      </div>
      <div style="margin-top:8px;font-size:11.5px;">
        <div style="display:flex;justify-content:space-between;"><span class="k">2-Jaw Blunt Throttle</span><span class="v" id="vThr">100%</span></div>
        <div class="bar-wrap"><div class="bar green" id="barThr" style="width:100%"></div></div>
      </div>
      <div style="margin-top:7px;font-size:11.5px;">
        <div style="display:flex;justify-content:space-between;"><span class="k">K185W Delivered / Raw</span><span class="v" id="vF2">0 / 0 N</span></div>
        <div class="bar-wrap"><div class="bar" id="barF2" style="width:0%"></div></div>
      </div>
    </div>

    <div class="card">
      <h3><span>Hidden World Truth (Debrief)</span><span style="color:#fb7185;">ISOLATED</span></h3>
      <div class="grid2">
        <div class="kv"><span class="k">Wind |W|</span><span class="v rose" id="vWind">0.0 m/s</span></div>
        <div class="kv"><span class="k">Bleed %</span><span class="v rose" id="vBld">19.0%</span></div>
        <div class="kv"><span class="k">Wind X/Y</span><span class="v" id="vWxy">0, 0</span></div>
        <div class="kv"><span class="k">M1 Thrust</span><span class="v amber" id="vF1">0 N</span></div>
      </div>
      <div style="margin-top:6px;font-size:11px;color:#94a3b8;line-height:1.35;">
        Flight Computer has <b>ZERO</b> access to Wind or Bleed%. Supersonic attachment bleeds 18–20% even at 0% throttle.
      </div>
    </div>

    <div class="card">
      <h3><span>Top-Down Ground Track &amp; MC Bullseye</span></h3>
      <canvas id="minimap" width="290" height="138"></canvas>
      <div style="margin-top:5px;font-size:11px;color:#94a3b8;" id="mcNote"></div>
    </div>
  </aside>
</main>

<footer>
  <button class="btn active" id="btnPlay">Pause</button>
  <button class="btn" id="btnSpeed">1.0x</button>
  <input type="range" id="scrubber" min="0" max="100" value="0" />
  <span class="time-lbl" id="timeLbl">T+0.00 s</span>
</footer>

<script>
const DATA = {payload};
const FRAMES = DATA.frames;
const SUMM = DATA.summary;
const MC = DATA.mc;

const canvas = document.getElementById("scene");
const ctx = canvas.getContext("2d");
const mini = document.getElementById("minimap");
const mctx = mini.getContext("2d");

let idx = 0;
let playing = true;
let speed = 1.0;
const speeds = [0.25, 0.5, 1.0, 2.5, 6.0];
let spIdx = 2;
let camMode = "follow";
let camYaw = 0.65;
let camPitch = 0.36;
let camZoom = 1.0;
let drag = false, lastX = 0, lastY = 0;

const scrubber = document.getElementById("scrubber");
scrubber.max = FRAMES.length - 1;
document.getElementById("mcNote").textContent =
  "Baseline Pad Err: " + SUMM.pad_error_m + " m (" + SUMM.touchdown_tilt_deg + " deg tilt) | Monte Carlo: " +
  MC.passed + "/" + MC.total + " <=4m bullseye, 10/10 upright landed.";

function resize() {{
  const r = canvas.parentElement.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.max(1, Math.floor(r.width * dpr));
  canvas.height = Math.max(1, Math.floor(r.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}}
window.addEventListener("resize", resize);
resize();

canvas.addEventListener("mousedown", e => {{ drag = true; lastX = e.clientX; lastY = e.clientY; }});
window.addEventListener("mouseup", () => drag = false);
window.addEventListener("mousemove", e => {{
  if (!drag) return;
  camYaw -= (e.clientX - lastX) * 0.007;
  camPitch = Math.max(-0.2, Math.min(1.45, camPitch + (e.clientY - lastY) * 0.007));
  lastX = e.clientX; lastY = e.clientY;
}});
canvas.addEventListener("wheel", e => {{
  e.preventDefault();
  camZoom = Math.max(0.25, Math.min(6.0, camZoom * (e.deltaY > 0 ? 1.12 : 0.89)));
}}, {{ passive: false }});

document.querySelectorAll("[data-cam]").forEach(b => b.addEventListener("click", () => {{
  camMode = b.dataset.cam;
  camZoom = 1.0;
  document.querySelectorAll("[data-cam]").forEach(x => x.classList.toggle("active", x === b));
}}));

document.querySelectorAll("[data-jump]").forEach(b => b.addEventListener("click", () => {{
  const target = b.dataset.jump;
  const found = FRAMES.findIndex(f => f.st === target);
  if (found >= 0) {{
    idx = found;
    scrubber.value = idx;
    if (target === "HOVERSLAM_PID" || target === "BLEED_SHUTOFF_SETTLE") {{
      camMode = "pad";
      spIdx = 0; speed = speeds[spIdx];
      document.getElementById("btnSpeed").textContent = speed + "x";
      document.querySelectorAll("[data-cam]").forEach(x => x.classList.toggle("active", x.dataset.cam === "pad"));
    }} else if (target === "AERO_GLIDE_RETURN") {{
      camMode = "overview";
      spIdx = 3; speed = speeds[spIdx];
      document.getElementById("btnSpeed").textContent = speed + "x";
      document.querySelectorAll("[data-cam]").forEach(x => x.classList.toggle("active", x.dataset.cam === "overview"));
    }}
  }}
}}));

document.getElementById("btnPlay").addEventListener("click", () => {{
  playing = !playing;
  document.getElementById("btnPlay").textContent = playing ? "Pause" : "Play";
}});
document.getElementById("btnSpeed").addEventListener("click", () => {{
  spIdx = (spIdx + 1) % speeds.length;
  speed = speeds[spIdx];
  document.getElementById("btnSpeed").textContent = speed + "x";
}});
scrubber.addEventListener("input", () => {{ idx = parseInt(scrubber.value, 10) || 0; }});
window.addEventListener("keydown", e => {{
  if (e.code === "Space") {{ e.preventDefault(); document.getElementById("btnPlay").click(); }}
}});

function qRot(q, v) {{
  const w = q[0], x = q[1], y = q[2], z = q[3];
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx)
  ];
}}

function project(pt, eye, target, fov, W, H) {{
  const fx = target[0] - eye[0], fy = target[1] - eye[1], fz = target[2] - eye[2];
  const fl = Math.hypot(fx, fy, fz) || 1;
  const fwd = [fx / fl, fy / fl, fz / fl];
  const rx = fwd[1], ry = -fwd[0];
  const rl = Math.hypot(rx, ry) || 1;
  const right = [rx / rl, ry / rl, 0];
  const up = [
    right[1] * fwd[2] - right[2] * fwd[1],
    right[2] * fwd[0] - right[0] * fwd[2],
    right[0] * fwd[1] - right[1] * fwd[0]
  ];
  const dx = pt[0] - eye[0], dy = pt[1] - eye[1], dz = pt[2] - eye[2];
  const cx = dx * right[0] + dy * right[1] + dz * right[2];
  const cy = dx * up[0] + dy * up[1] + dz * up[2];
  const cz = dx * fwd[0] + dy * fwd[1] + dz * fwd[2];
  if (cz < 0.08) return null;
  const s = (H * 0.5) / Math.tan(fov * 0.5) / cz;
  return [W * 0.5 + cx * s, H * 0.5 - cy * s, cz, s];
}}

function drawLine3D(a, b, eye, tgt, fov, W, H, col, lw) {{
  const pa = project(a, eye, tgt, fov, W, H);
  const pb = project(b, eye, tgt, fov, W, H);
  if (!pa || !pb) return;
  ctx.strokeStyle = col;
  ctx.lineWidth = lw;
  ctx.beginPath();
  ctx.moveTo(pa[0], pa[1]);
  ctx.lineTo(pb[0], pb[1]);
  ctx.stroke();
}}

function drawPoly3D(pts, eye, tgt, fov, W, H, fill, stroke) {{
  const pr = [];
  for (const p of pts) {{
    const pp = project(p, eye, tgt, fov, W, H);
    if (!pp) return;
    pr.push(pp);
  }}
  ctx.beginPath();
  ctx.moveTo(pr[0][0], pr[0][1]);
  for (let i = 1; i < pr.length; i++) ctx.lineTo(pr[i][0], pr[i][1]);
  ctx.closePath();
  if (fill) {{ ctx.fillStyle = fill; ctx.fill(); }}
  if (stroke) {{ ctx.strokeStyle = stroke; ctx.lineWidth = 1.0; ctx.stroke(); }}
}}

function drawMinimap(f) {{
  const W = mini.width, H = mini.height;
  mctx.clearRect(0, 0, W, H);
  // Bounds around [-800..150, -100..750]
  const mapX = x => 35 + ((x + 760) / 960) * (W - 60);
  const mapY = y => H - 20 - ((y + 80) / 800) * (H - 35);
  // Pad crosshair
  const px0 = mapX(0), py0 = mapY(0);
  mctx.strokeStyle = "#334155"; mctx.lineWidth = 1;
  mctx.beginPath(); mctx.moveTo(px0 - 8, py0); mctx.lineTo(px0 + 8, py0); mctx.moveTo(px0, py0 - 8); mctx.lineTo(px0, py0 + 8); mctx.stroke();
  // Full track
  for (let i = 1; i < FRAMES.length; i++) {{
    const a = FRAMES[i - 1], b = FRAMES[i];
    mctx.strokeStyle = b.st === "LAUNCH" || b.st === "COAST_ASCENT" ? "#f97316" : (b.st === "AERO_GLIDE_RETURN" ? "#38bdf8" : "#22c55e");
    mctx.lineWidth = 1.6;
    mctx.beginPath();
    mctx.moveTo(mapX(a.p[0]), mapY(a.p[1]));
    mctx.lineTo(mapX(b.p[0]), mapY(b.p[1]));
    mctx.stroke();
  }}
  // Pad star
  mctx.fillStyle = "#facc15";
  mctx.beginPath(); mctx.arc(px0, py0, 4, 0, Math.PI * 2); mctx.fill();
  // Current rocket dot
  mctx.fillStyle = "#ffffff";
  mctx.beginPath(); mctx.arc(mapX(f.p[0]), mapY(f.p[1]), 4.2, 0, Math.PI * 2); mctx.fill();
  mctx.fillStyle = "#94a3b8"; mctx.font = "10px monospace";
  mctx.fillText("PAD (0,0)", px0 - 22, py0 + 14);
  mctx.fillText("APOGEE (" + SUMM.apogee_horiz_dist_m + "m)", mapX(SUMM.apogee_xy_m[0]) + 5, mapY(SUMM.apogee_xy_m[1]) + 4);
}}

function renderFrame(f) {{
  const W = canvas.clientWidth, H = canvas.clientHeight;
  ctx.clearRect(0, 0, W, H);

  // Camera eye & target
  let tgt, dist;
  if (camMode === "overview") {{
    tgt = [-280, 260, 1150];
    dist = 3600 * camZoom;
  }} else if (camMode === "pad") {{
    tgt = [f.p[0] * 0.35, f.p[1] * 0.35, Math.min(28, Math.max(2.0, f.p[2] * 0.5))];
    dist = (f.p[2] > 60 ? 85 : 22) * camZoom;
  }} else if (camMode === "chase") {{
    tgt = [f.p[0], f.p[1], Math.max(1.2, f.p[2])];
    dist = 14 * camZoom;
  }} else {{
    tgt = [f.p[0], f.p[1], Math.max(1.5, f.p[2])];
    dist = (f.p[2] > 200 ? 11.5 : 8.5) * camZoom;
  }}
  const eye = [
    tgt[0] + dist * Math.cos(camPitch) * Math.cos(camYaw),
    tgt[1] + dist * Math.cos(camPitch) * Math.sin(camYaw),
    Math.max(0.6, tgt[2] + dist * Math.sin(camPitch))
  ];
  const fov = 0.82;

  // Ground grid & launch/landing bullseye pad
  const gridSpan = camMode === "overview" ? 1200 : 80;
  const gridStep = camMode === "overview" ? 150 : 10;
  for (let g = -gridSpan; g <= gridSpan; g += gridStep) {{
    drawLine3D([g, -gridSpan, 0], [g, gridSpan, 0], eye, tgt, fov, W, H, "#1e293b", 0.8);
    drawLine3D([-gridSpan, g, 0], [gridSpan, g, 0], eye, tgt, fov, W, H, "#1e293b", 0.8);
  }}
  // Pad rings (4 m bullseye + 10 m recovery pad)
  for (const [rad, col] of [[4.0, "#22c55e"], [10.0, "#38bdf8"]]) {{
    for (let k = 0; k < 36; k++) {{
      const a0 = (k / 36) * Math.PI * 2, a1 = ((k + 1) / 36) * Math.PI * 2;
      drawLine3D([rad * Math.cos(a0), rad * Math.sin(a0), 0.02], [rad * Math.cos(a1), rad * Math.sin(a1), 0.02], eye, tgt, fov, W, H, col, 1.8);
    }}
  }}
  // Monte Carlo touchdown pins on ground
  for (const r of MC.runs) {{
    const pp = project([r.touchdown_xy_m[0], r.touchdown_xy_m[1], 0.05], eye, tgt, fov, W, H);
    if (pp && pp[2] < 220) {{
      ctx.fillStyle = r.success ? "#22c55e99" : "#f59e0b99";
      ctx.beginPath(); ctx.arc(pp[0], pp[1], 3.2, 0, Math.PI * 2); ctx.fill();
    }}
  }}

  // 3D Flight Trajectory Trail
  const stepTrail = camMode === "overview" ? 2 : 1;
  for (let i = stepTrail; i <= idx; i += stepTrail) {{
    const a = FRAMES[i - stepTrail], b = FRAMES[i];
    const col = b.st === "LAUNCH" || b.st === "COAST_ASCENT" ? "#f97316aa" :
                b.st === "AERO_GLIDE_RETURN" ? "#38bdf8aa" : "#22c55ecc";
    drawLine3D(a.p, b.p, eye, tgt, fov, W, H, col, camMode === "overview" ? 2.2 : 1.8);
  }}

  // Jettisoned Fairing & Spent N2000W Booster
  if (f.fa && f.fa[2] > 0.5) {{
    const pf = project(f.fa, eye, tgt, fov, W, H);
    if (pf) {{ ctx.fillStyle = "#e2e8f0"; ctx.beginPath(); ctx.arc(pf[0], pf[1], 3.2, 0, Math.PI * 2); ctx.fill(); }}
  }}
  if (f.b1 && f.b1[2] > 0.5) {{
    const pb = project(f.b1, eye, tgt, fov, W, H);
    if (pb) {{ ctx.fillStyle = "#b91c1c"; ctx.beginPath(); ctx.arc(pb[0], pb[1], 3.8, 0, Math.PI * 2); ctx.fill(); }}
  }}

  // Visual rocket scale (1:1 close-up, boosted in 3.6 km overview so always visible!)
  const sc = camMode === "overview" ? 28.0 : 1.0;
  const toW = b => {{
    const r = qRot(f.q, [b[0] * sc, b[1] * sc, b[2] * sc]);
    return [f.p[0] + r[0], f.p[1] + r[1], f.p[2] + r[2]];
  }};

  const zCg = (f.st === "LAUNCH" || f.st === "COAST_ASCENT") ? 1.02 : 1.23;
  const zTop = (f.st === "LAUNCH" || f.st === "COAST_ASCENT") ? 2.85 : 2.05;
  const pAft = toW([0, 0, 0.0 - zCg]);
  const pTop = toW([0, 0, 2.05 - zCg]);
  const pNose = toW([0, 0, zTop - zCg]);

  // Shadow on ground
  if (f.p[2] < 120) {{
    const sh = project([f.p[0], f.p[1], 0.02], eye, tgt, fov, W, H);
    if (sh) {{
      ctx.fillStyle = "rgba(0,0,0,0.45)";
      ctx.beginPath(); ctx.ellipse(sh[0], sh[1], 14 / Math.max(1, sh[2] * 0.07), 7 / Math.max(1, sh[2] * 0.07), 0, 0, Math.PI * 2); ctx.fill();
    }}
  }}

  // 4x Composite Glide Wings + Orange Articulated Aero Flaps
  const finAngles = [0, 90, 180, 270];
  const flDefl = [f.fl[1], f.fl[0], -f.fl[1], -f.fl[0]];
  for (let k = 0; k < 4; k++) {{
    const a = finAngles[k] * Math.PI / 180;
    const ca = Math.cos(a), sa = Math.sin(a);
    const wPts = [
      toW([0.095*ca, 0.095*sa, 0.065 - zCg]),
      toW([0.280*ca, 0.280*sa, 0.065 - zCg]),
      toW([0.280*ca, 0.280*sa, 0.230 - zCg]),
      toW([0.095*ca, 0.095*sa, 0.415 - zCg])
    ];
    drawPoly3D(wPts, eye, tgt, fov, W, H, "#94a3b8cc", "#cbd5e1");
    // Deflected trailing-edge aero flap
    const dRad = (flDefl[k] || 0) * Math.PI / 180;
    const tx = -sa * Math.sin(dRad) * 0.062, ty = ca * Math.sin(dRad) * 0.062;
    const tz = -Math.cos(dRad) * 0.062;
    const fPts = [
      toW([0.100*ca, 0.100*sa, 0.062 - zCg]),
      toW([0.276*ca, 0.276*sa, 0.062 - zCg]),
      toW([0.276*ca + tx, 0.276*sa + ty, 0.062 - zCg + tz]),
      toW([0.100*ca + tx, 0.100*sa + ty, 0.062 - zCg + tz])
    ];
    drawPoly3D(fPts, eye, tgt, fov, W, H, "#f97316ee", "#fed7aa");
  }}

  // Main Aluminum Hull + Nose Fairing (before staging)
  const hullPx = Math.max(3, Math.min(26, (project(pAft, eye, tgt, fov, W, H)?.[3] || 6) * 0.19 * sc));
  drawLine3D(pAft, pTop, eye, tgt, fov, W, H, "#e2e8f0", hullPx);
  if (f.st === "LAUNCH" || f.st === "COAST_ASCENT") {{
    drawLine3D(pTop, pNose, eye, tgt, fov, W, H, "#f8fafc", hullPx * 0.65);
  }} else {{
    // Forward v6.1 TVC bay bronze/cyan accent ring
    const pBay0 = toW([0, 0, 1.78 - zCg]);
    drawLine3D(pBay0, pTop, eye, tgt, fov, W, H, "#38bdf8", hullPx * 0.92);
  }}

  // 4x Hinged Carbon Landing Legs (at 45, 135, 225, 315 deg, Z_hinge = 2.06 m, L = 0.48 m)
  const lr = f.leg * Math.PI / 180;
  for (const deg of [45, 135, 225, 315]) {{
    const a = deg * Math.PI / 180;
    const pH = toW([0.080 * Math.cos(a), 0.080 * Math.sin(a), 2.060 - zCg]);
    const rTip = 0.080 + 0.480 * Math.sin(lr);
    const zTip = 2.060 + 0.480 * Math.cos(lr);
    const pF = toW([rTip * Math.cos(a), rTip * Math.sin(a), zTip - zCg]);
    drawLine3D(pH, pF, eye, tgt, fov, W, H, "#cbd5e1", Math.max(2, hullPx * 0.22));
    const pf2d = project(pF, eye, tgt, fov, W, H);
    if (pf2d) {{
      ctx.fillStyle = "#f59e0b";
      ctx.beginPath(); ctx.arc(pf2d[0], pf2d[1], Math.max(2.2, hullPx * 0.22), 0, Math.PI * 2); ctx.fill();
    }}
  }}

  // M1 Launch Plume (AeroTech N2000W)
  if (f.f1 > 10) {{
    const plen = (0.8 + (f.f1 / 2800) * 3.8);
    const pTip = toW([0, 0, -plen - zCg]);
    drawLine3D(pAft, pTip, eye, tgt, fov, W, H, "#fb923c", hullPx * 1.15);
    drawLine3D(pAft, toW([0, 0, -plen * 0.55 - zCg]), eye, tgt, fov, W, H, "#fef08a", hullPx * 0.55);
  }}

  // M2 Landing Plume (AeroTech K185W + v6.1 Cardan Gimbal + 18-20% Bleed Plume!)
  if (f.f2a > 2.0) {{
    const pr = f.tvc[0] * Math.PI / 180, yr = f.tvc[1] * Math.PI / 180;
    const isBleed = f.thr < 5.0;
    const plen = isBleed ? (0.35 + (f.f2a / 60) * 0.75) : (0.55 + (f.f2a / 340) * 2.1);
    const pNoz = toW([0, 0, 2.05 - zCg]);
    const pPlume = toW([-Math.sin(pr) * plen, -Math.sin(yr) * plen, (2.05 - zCg) + Math.cos(Math.hypot(pr, yr)) * plen]);
    drawLine3D(pNoz, pPlume, eye, tgt, fov, W, H, isBleed ? "#f43f5ecc" : "#38bdf8dd", hullPx * (isBleed ? 0.55 : 0.85));
    drawLine3D(pNoz, toW([-Math.sin(pr)*plen*0.5, -Math.sin(yr)*plen*0.5, (2.05 - zCg) + plen*0.5]), eye, tgt, fov, W, H, "#ffffffdd", hullPx * 0.35);
  }}

  // Hidden Wind Vector Arrow near rocket (purple, post-flight debrief visualization)
  if (camMode !== "overview") {{
    const wStart = [f.p[0], f.p[1], f.p[2] + 1.8];
    const wEnd = [wStart[0] + f.w[0] * 0.22, wStart[1] + f.w[1] * 0.22, wStart[2]];
    drawLine3D(wStart, wEnd, eye, tgt, fov, W, H, "#a855f7cc", 2.2);
  }}

  // Update HUD Telemetry
  const bz = qRot(f.q, [0, 0, 1]);
  const tiltDeg = (f.st === "LAUNCH" || f.st === "COAST_ASCENT")
    ? Math.acos(Math.max(-1, Math.min(1, bz[2]))) * 180 / Math.PI
    : Math.acos(Math.max(-1, Math.min(1, -bz[2]))) * 180 / Math.PI;
  document.getElementById("phasePill").textContent = f.st;
  document.getElementById("vAlt").textContent = f.p[2].toFixed(1) + " m";
  document.getElementById("vFoot").textContent = f.hf.toFixed(2) + " m";
  document.getElementById("vDist").textContent = Math.hypot(f.p[0], f.p[1]).toFixed(1) + " m";
  document.getElementById("vMach").textContent = f.m.toFixed(2);
  document.getElementById("vVz").textContent = f.v[2].toFixed(2) + " m/s";
  document.getElementById("vVh").textContent = Math.hypot(f.v[0], f.v[1]).toFixed(2) + " m/s";
  document.getElementById("vTilt").textContent = tiltDeg.toFixed(2) + "\\u00b0";
  document.getElementById("vLeg").textContent = f.leg.toFixed(1) + "\\u00b0";
  document.getElementById("vTvcP").textContent = f.tvc[0].toFixed(2) + "\\u00b0";
  document.getElementById("vTvcY").textContent = f.tvc[1].toFixed(2) + "\\u00b0";
  document.getElementById("vFlX").textContent = f.fl[0].toFixed(1) + "\\u00b0";
  document.getElementById("vFlY").textContent = f.fl[1].toFixed(1) + "\\u00b0";
  document.getElementById("vThr").textContent = f.thr.toFixed(0) + "%";
  document.getElementById("barThr").style.width = Math.max(0, Math.min(100, f.thr)) + "%";
  document.getElementById("barThr").className = f.thr < 5 && f.f2r > 5 ? "bar bleed" : "bar green";
  document.getElementById("vF2").textContent = f.f2a.toFixed(1) + " / " + f.f2r.toFixed(1) + " N";
  document.getElementById("barF2").style.width = Math.min(100, (f.f2a / 345) * 100) + "%";
  document.getElementById("vWind").textContent = Math.hypot(f.w[0], f.w[1]).toFixed(1) + " m/s";
  document.getElementById("vWxy").textContent = f.w[0].toFixed(1) + ", " + f.w[1].toFixed(1);
  document.getElementById("vBld").textContent = f.bld.toFixed(2) + "%";
  document.getElementById("vF1").textContent = f.f1.toFixed(0) + " N";
  document.getElementById("timeLbl").textContent = "T+" + f.t.toFixed(2) + " s";
  drawMinimap(f);
}}

let lastTs = performance.now();
let accum = 0;
function loop(ts) {{
  const dt = Math.min(0.08, (ts - lastTs) / 1000);
  lastTs = ts;
  if (playing) {{
    accum += dt * speed * 24;
    while (accum >= 1.0) {{
      accum -= 1.0;
      if (idx < FRAMES.length - 1) idx++;
      else idx = 0;
    }}
    scrubber.value = idx;
  }}
  renderFrame(FRAMES[idx]);
  requestAnimationFrame(loop);
}}
requestAnimationFrame(loop);
</script>
</body>
</html>
"""

with open(OUT_HTML, "w", encoding="utf-8") as f:
    f.write(html)
print(f"Wrote offline 3D flight viewer -> {OUT_HTML} ({len(html)//1024} KB, {len(compact)} frames)")
