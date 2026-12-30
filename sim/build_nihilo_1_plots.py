import json
import math
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FLIGHT_PATH = os.path.join(ROOT, "data", "nihilo_1_flight.json")
MC_PATH = os.path.join(ROOT, "data", "nihilo_1_monte_carlo.json")
OUT_PNG = os.path.join(ROOT, "media", "nihilo_1_telemetry.png")

with open(FLIGHT_PATH, "r", encoding="utf-8") as f:
    flight = json.load(f)
with open(MC_PATH, "r", encoding="utf-8") as f:
    mc = json.load(f)

summ = flight["summary"]
frames = flight["frames"]

t = np.array([fr["t"] for fr in frames])
x = np.array([fr["pos"][0] for fr in frames])
y = np.array([fr["pos"][1] for fr in frames])
z = np.array([fr["pos"][2] for fr in frames])
vx = np.array([fr["vel"][0] for fr in frames])
vy = np.array([fr["vel"][1] for fr in frames])
vz = np.array([fr["vel"][2] for fr in frames])
vh = np.hypot(vx, vy)
mach = np.array([fr["mach"] for fr in frames])
fm1 = np.array([fr["f_m1"] for fr in frames])
fm2_raw = np.array([fr["f_m2_raw"] for fr in frames])
fm2_act = np.array([fr["f_m2_actual"] for fr in frames])
thr = np.array([fr["throttle_pct"] for fr in frames])
bleed = np.array([fr["bleed_pct"] for fr in frames])
tvc_p = np.array([fr["tvc_deg"][0] for fr in frames])
tvc_y = np.array([fr["tvc_deg"][1] for fr in frames])
fl_x = np.array([fr["flaps"][0] for fr in frames])
fl_y = np.array([fr["flaps"][1] for fr in frames])
wx = np.array([fr["wind"][0] for fr in frames])
wy = np.array([fr["wind"][1] for fr in frames])
wmag = np.hypot(wx, wy)
hf = np.array([fr["h_foot_agl"] for fr in frames])
states = [fr["state"] for fr in frames]

plt.style.use("dark_background")
fig = plt.figure(figsize=(18, 11.5), dpi=160, facecolor="#0b0f17")
gs = gridspec.GridSpec(3, 3, figure=fig, hspace=0.40, wspace=0.32, left=0.055, right=0.945, top=0.895, bottom=0.065)

fig.suptitle(
    f"NIHILO-1  |  Isolated 6-DOF Flight & Bleed-Aware PID/LQR Landing Telemetry\n"
    f"N2000W Ascent ({summ['apogee_alt_m']:.0f} m AGL, {summ['apogee_horiz_dist_m']:.0f} m Downrange, Mach {summ['max_mach']:.2f})  |  "
    f"Aero Wing-Flap Glide  |  K185W + v6.1 800N Gimbal  |  {summ['closed_paddle_bleed_mean_pct']:.2f}% Random Bleed  |  "
    f"Pad Err {summ['pad_error_m']:.2f} m, Tilt {summ['touchdown_tilt_deg']:.2f} deg",
    fontsize=10.5, fontweight="bold", color="#f1f5f9", y=0.972,
)

def style_ax(ax, title, xlabel, ylabel):
    ax.set_facecolor("#111827")
    ax.set_title(title, fontsize=10.5, fontweight="bold", color="#e2e8f0", pad=7)
    ax.set_xlabel(xlabel, fontsize=8.8, color="#94a3b8")
    ax.set_ylabel(ylabel, fontsize=8.8, color="#94a3b8")
    ax.tick_params(colors="#cbd5e1", labelsize=8)
    ax.grid(True, color="#1e293b", linewidth=0.7, alpha=0.9)
    for sp in ax.spines.values():
        sp.set_color("#334155")

# 1) Top-Down Ground Track (Launch -> Far Apogee -> Aero Glide Return -> Pad)
ax1 = fig.add_subplot(gs[0, 0])
style_ax(ax1, "Top-Down Ground Track (900 m Downrange Glide-Back)", "East X (m)", "North Y (m)")
idx_stage = next(i for i, s in enumerate(states) if s == "APOGEE_STAGE_FLIP")
idx_ign = next(i for i, s in enumerate(states) if s == "HOVERSLAM_PID")
ax1.plot(x[:idx_stage+1], y[:idx_stage+1], color="#f97316", lw=2.2, label="Ascent (N2000W + Coast)")
ax1.plot(x[idx_stage:idx_ign+1], y[idx_stage:idx_ign+1], color="#38bdf8", lw=2.2, label="Aero Wing-Flap Glide")
ax1.plot(x[idx_ign:], y[idx_ign:], color="#22c55e", lw=2.6, label="K185W Hoverslam + Settle")
ax1.scatter([0], [0], s=85, marker="*", color="#facc15", zorder=6, label="Launch / Landing Pad (0,0)")
ax1.scatter([summ["apogee_xy_m"][0]], [summ["apogee_xy_m"][1]], s=55, color="#f43f5e", zorder=6, label=f"Apogee ({summ['apogee_horiz_dist_m']:.0f} m)")
ax1.legend(loc="lower left", fontsize=7.3, facecolor="#0f172a", edgecolor="#334155")
ax1.set_aspect("equal", adjustable="datalim")

# 2) Altitude & Vertical Speed Profile
ax2 = fig.add_subplot(gs[0, 1])
style_ax(ax2, "Altitude (AGL) & Supersonic Mach Profile", "Mission Time (s)", "Altitude (m)")
ax2.plot(t, z, color="#38bdf8", lw=2.2, label="Altitude AGL (m)")
ax2.axvline(summ["stage_time_s"], color="#f43f5e", ls="--", lw=1.0, alpha=0.8, label=f"Stage/Flip ({summ['stage_time_s']:.1f}s)")
ax2.axvline(summ["m2_ignite_time_s"], color="#22c55e", ls="--", lw=1.0, alpha=0.8, label=f"K185W Ignite ({summ['m2_ignite_time_s']:.1f}s)")
ax2_r = ax2.twinx()
ax2_r.plot(t, mach, color="#f59e0b", lw=1.5, alpha=0.85, label="Mach Number")
ax2_r.set_ylabel("Mach Number", fontsize=8.8, color="#f59e0b")
ax2_r.tick_params(colors="#f59e0b", labelsize=8)
ax2_r.spines["right"].set_color("#f59e0b")
lines1, labels1 = ax2.get_legend_handles_labels()
lines2, labels2 = ax2_r.get_legend_handles_labels()
ax2.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=7.2, facecolor="#0f172a", edgecolor="#334155")

# 3) 10-Seed Monte Carlo Landing Bullseye (Isolated Wind/Gusts + Random 18-20% Bleed)
ax3 = fig.add_subplot(gs[0, 2])
style_ax(ax3, f"10-Seed Monte Carlo Bullseye ({mc['passed']}/{mc['total']} <=4m, 10/10 Upright)", "Landing X (m)", "Landing Y (m)")
for r_ring, col, lbl in [(4.0, "#22c55e", "4 m Bullseye"), (10.0, "#38bdf8", "10 m Pad"), (15.0, "#64748b", "15 m Zone")]:
    ang = np.linspace(0, 2 * math.pi, 120)
    ax3.plot(r_ring * np.cos(ang), r_ring * np.sin(ang), ls="--", lw=1.1, color=col, alpha=0.75, label=lbl)
for r in mc["runs"]:
    c = "#22c55e" if r["success"] else "#f59e0b"
    ax3.scatter([r["touchdown_xy_m"][0]], [r["touchdown_xy_m"][1]], s=62, color=c, edgecolor="#0b0f17", lw=0.8, zorder=5)
    ax3.annotate(f"s{r['seed']}", (r["touchdown_xy_m"][0] + 0.35, r["touchdown_xy_m"][1] + 0.35), fontsize=7.2, color="#e2e8f0")
ax3.scatter([0], [0], s=80, marker="+", color="#facc15", lw=2.0, zorder=6)
ax3.set_xlim(-15.5, 15.5)
ax3.set_ylim(-15.5, 15.5)
ax3.set_aspect("equal")
ax3.legend(loc="upper left", fontsize=7.2, facecolor="#0f172a", edgecolor="#334155")

# 4) Aero Wing Control Flaps (Glide Return + Early Hoverslam Assist)
ax4 = fig.add_subplot(gs[1, 0])
style_ax(ax4, "4x Articulated Aero Wing Flap Deflections (±35 deg)", "Mission Time (s)", "Flap Deflection (deg)")
ax4.plot(t, fl_x, color="#f97316", lw=1.6, label="Flap X-Axis (deg)")
ax4.plot(t, fl_y, color="#38bdf8", lw=1.6, label="Flap Y-Axis (deg)")
ax4.axhline(35, color="#475569", ls=":", lw=0.9)
ax4.axhline(-35, color="#475569", ls=":", lw=0.9)
ax4.set_xlim(22.0, summ["flight_time_s"])
ax4.legend(loc="upper right", fontsize=7.6, facecolor="#0f172a", edgecolor="#334155")

# 5) Hidden World Environment Wind + Stochastic Gusts (Isolated from MCU!)
ax5 = fig.add_subplot(gs[1, 1])
style_ax(ax5, "Hidden World Wind & Stochastic OU Gusts (Zero MCU Access)", "Mission Time (s)", "Wind Speed (m/s)")
ax5.plot(t, wmag, color="#a855f7", lw=2.0, label=f"Total Wind |W| (peak {summ['max_wind_ms']:.1f} m/s)")
ax5.plot(t, wx, color="#38bdf8", lw=1.2, alpha=0.8, label="Wind X (East)")
ax5.plot(t, wy, color="#fb7185", lw=1.2, alpha=0.8, label="Wind Y (North)")
ax5.legend(loc="upper right", fontsize=7.5, facecolor="#0f172a", edgecolor="#334155")

# 6) Terminal Hoverslam & Bleed-Aware Touchdown Zoom (t_ign - 0.5 .. end)
t0_z = summ["m2_ignite_time_s"] - 0.4
m_z = t >= t0_z
ax6 = fig.add_subplot(gs[1, 2])
style_ax(ax6, "Terminal Burn: Foot AGL & Descent Velocity", "Mission Time (s)", "Foot AGL (m)")
ax6.plot(t[m_z], hf[m_z], color="#38bdf8", lw=2.2, label="Foot AGL (m)")
ax6.axvline(summ["cutoff_time_s"], color="#f43f5e", ls="--", lw=1.1, label="0% Jaw Clamp (Bleed Only)")
ax6.axvline(summ["touchdown_time_s"], color="#22c55e", ls="--", lw=1.1, label=f"Touchdown ({summ['touchdown_vz_ms']:.2f} m/s)")
ax6_r = ax6.twinx()
ax6_r.plot(t[m_z], vz[m_z], color="#fb923c", lw=1.8, label="Vz (m/s)")
ax6_r.plot(t[m_z], vh[m_z], color="#a3e635", lw=1.5, ls="-.", label="Vhoriz (m/s)")
ax6_r.set_ylabel("Velocity (m/s)", fontsize=8.8, color="#fb923c")
ax6_r.tick_params(colors="#fb923c", labelsize=8)
l1, lb1 = ax6.get_legend_handles_labels()
l2, lb2 = ax6_r.get_legend_handles_labels()
ax6.legend(l1 + l2, lb1 + lb2, loc="center right", fontsize=7.0, facecolor="#0f172a", edgecolor="#334155")

# 7) K185W Raw vs Actual Thrust vs 18-20% Randomized Supersonic Bleed Floor!
ax7 = fig.add_subplot(gs[2, 0:2])
style_ax(ax7, "AeroTech K185W Thrust, 2-Jaw Throttle % & 18-20% Randomized Closed-Paddle Bleed Floor", "Mission Time (s)", "Thrust (N)")
ax7.plot(t[m_z], fm2_raw[m_z], color="#94a3b8", lw=1.6, ls="--", label="K185W Raw Nozzle Thrust (N)")
ax7.plot(t[m_z], fm2_act[m_z], color="#22c55e", lw=2.4, label="Actual Delivered Thrust w/ Bleed (N)")
ax7.fill_between(t[m_z], 0.18 * fm2_raw[m_z], 0.20 * fm2_raw[m_z], color="#f43f5e", alpha=0.35, label="18-20% Closed-Paddle Supersonic Bleed Band")
ax7.axhline(109.0, color="#facc15", ls=":", lw=1.2, label="Vehicle Landing Weight (~109 N)")
ax7.axvline(summ["cutoff_time_s"], color="#f43f5e", ls="--", lw=1.2)
ax7_r = ax7.twinx()
ax7_r.plot(t[m_z], thr[m_z], color="#38bdf8", lw=1.5, alpha=0.85, label="2-Jaw Throttle Opening (%)")
ax7_r.set_ylabel("Throttle Opening (%)", fontsize=8.8, color="#38bdf8")
ax7_r.set_ylim(-5, 110)
ax7_r.tick_params(colors="#38bdf8", labelsize=8)
l1, lb1 = ax7.get_legend_handles_labels()
l2, lb2 = ax7_r.get_legend_handles_labels()
ax7.legend(l1 + l2, lb1 + lb2, loc="upper right", fontsize=7.6, facecolor="#0f172a", edgecolor="#334155")

# 8) v6.1 800N Swivel-Turret Cardan Gimbal Angles (±8.0 deg)
ax8 = fig.add_subplot(gs[2, 2])
style_ax(ax8, "v6.1 Cardan Gimbal Deflection (±8.0 deg)", "Mission Time (s)", "Gimbal Angle (deg)")
ax8.plot(t[m_z], tvc_p[m_z], color="#38bdf8", lw=1.9, label="Gimbal Pitch (deg)")
ax8.plot(t[m_z], tvc_y[m_z], color="#f97316", lw=1.9, label="Gimbal Yaw (deg)")
ax8.axhline(8.0, color="#f43f5e", ls=":", lw=1.0)
ax8.axhline(-8.0, color="#f43f5e", ls=":", lw=1.0)
ax8.axvline(summ["cutoff_time_s"], color="#f43f5e", ls="--", lw=1.0)
ax8.set_ylim(-9.5, 9.5)
ax8.legend(loc="lower right", fontsize=7.5, facecolor="#0f172a", edgecolor="#334155")

fig.savefig(OUT_PNG, dpi=160, facecolor=fig.get_facecolor())
plt.close(fig)
print(f"Saved telemetry dashboard -> {OUT_PNG}")
