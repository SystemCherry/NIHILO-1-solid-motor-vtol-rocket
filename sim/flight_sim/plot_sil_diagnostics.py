"""Post-flight GNC & Estimator Diagnostics Plotter for NIHILO-1 C++17 SIL / HIL flights.
Reads data/nihilo_1_sil_flight.json and saves media/nihilo_1_sil_diagnostics.png."""

import json
import math
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def build_diagnostics_plot(json_path: str, out_png: str) -> None:
    with open(json_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    frames = data["frames"]
    summ = data["summary"]
    t = [fr["t"] for fr in frames]
    z_true = [fr["pos"][2] for fr in frames]
    z_est = [fr["est_pos"][2] for fr in frames]
    err_xy = [math.hypot(fr["est_pos"][0] - fr["pos"][0], fr["est_pos"][1] - fr["pos"][1]) for fr in frames]
    err_z = [fr["est_pos"][2] - fr["pos"][2] for fr in frames]
    vz_true = [fr["vel"][2] for fr in frames]
    vz_est = [fr["est_vel"][2] for fr in frames]
    tvc_p = [fr["tvc_deg"][0] for fr in frames]
    tvc_y = [fr["tvc_deg"][1] for fr in frames]
    heim = [fr["heim_deg"] for fr in frames]
    thr = [fr["throttle_pct"] for fr in frames]

    fig, axs = plt.subplots(2, 2, figsize=(13, 8), dpi=130)
    fig.suptitle(
        f"NIHILO-1 C++17 SIL Diagnostics | Seed {summ['seed']} | Pad Err: {summ['pad_error_m']:.2f} m | "
        f"TD Vz: {summ['touchdown_vz_ms']:.2f} m/s | Tilt: {summ['touchdown_tilt_deg']:.2f} deg | "
        f"Pos RMSE: {summ['est_pos_rmse_m']:.2f} m",
        fontsize=11, fontweight="bold",
    )

    axs[0, 0].plot(t, z_true, label="True Alt (m)", lw=1.8)
    axs[0, 0].plot(t, z_est, "--", label="KF Est Alt (m)", lw=1.2)
    axs[0, 0].set_title("Altitude: Ground Truth vs 3-State Z KF")
    axs[0, 0].set_xlabel("Time (s)")
    axs[0, 0].set_ylabel("Altitude (m)")
    axs[0, 0].grid(True, alpha=0.3)
    axs[0, 0].legend()

    axs[0, 1].plot(t, err_xy, label="Horiz Pos Err (m)", lw=1.3)
    axs[0, 1].plot(t, err_z, label="Alt Err (m)", lw=1.3)
    axs[0, 1].set_title("Onboard Estimator Error vs Ground Truth")
    axs[0, 1].set_xlabel("Time (s)")
    axs[0, 1].set_ylabel("Error (m)")
    axs[0, 1].grid(True, alpha=0.3)
    axs[0, 1].legend()

    # Terminal landing window (last 10 s)
    t_end = t[-1]
    idx = [i for i, ti in enumerate(t) if ti >= t_end - 10.0]
    t_term = [t[i] for i in idx]
    axs[1, 0].plot(t_term, [tvc_p[i] for i in idx], label="TVC Pitch (deg)")
    axs[1, 0].plot(t_term, [tvc_y[i] for i in idx], label="TVC Yaw (deg)")
    axs[1, 0].plot(t_term, [heim[i] for i in idx], "--", label="Heim Misalign (deg)")
    axs[1, 0].axhline(8.0, color="r", ls=":", alpha=0.5)
    axs[1, 0].axhline(-8.0, color="r", ls=":", alpha=0.5)
    axs[1, 0].set_title("Terminal Burn: VESPER v6.2 Gimbal & Heim Angle")
    axs[1, 0].set_xlabel("Time (s)")
    axs[1, 0].set_ylabel("Angle (deg)")
    axs[1, 0].grid(True, alpha=0.3)
    axs[1, 0].legend(fontsize=8)

    axs[1, 1].plot(t_term, [vz_true[i] for i in idx], label="True Vz (m/s)")
    axs[1, 1].plot(t_term, [vz_est[i] for i in idx], "--", label="KF Est Vz (m/s)")
    ax2 = axs[1, 1].twinx()
    ax2.plot(t_term, [thr[i] for i in idx], color="tab:green", alpha=0.6, label="Throttle (%)")
    ax2.set_ylabel("Throttle (%)", color="tab:green")
    axs[1, 1].set_title("Terminal Burn: Vertical Velocity & Blunt-Jaw Throttle")
    axs[1, 1].set_xlabel("Time (s)")
    axs[1, 1].set_ylabel("Vz (m/s)")
    axs[1, 1].grid(True, alpha=0.3)
    axs[1, 1].legend(loc="lower left", fontsize=8)

    plt.tight_layout()
    plt.savefig(out_png)
    plt.close(fig)
    print(f"Saved SIL diagnostics plot -> {out_png}")


if __name__ == "__main__":
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    build_diagnostics_plot(
        os.path.join(root, "data", "nihilo_1_sil_flight.json"),
        os.path.join(root, "media", "nihilo_1_sil_diagnostics.png"),
    )
