#!/usr/bin/env python3
"""Generate per-run flight path + topic dashboards, 6 aggregate Monte Carlo overview plots,
and a comprehensive README index for the Lucerne Dry Lake 100 m X500 campaign."""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import os
import time
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
import pandas as pd

# Mission reference geometry (Lucerne Dry Lake, CA)
ORIGIN_LAT_DEG = 34.4950000
ORIGIN_LON_DEG = -116.9550000
TARGET_LAT_DEG = 34.4956359
TARGET_LON_DEG = -116.9542279
EARTH_RADIUS_M = 6371000.0
TARGET_N_M = (TARGET_LAT_DEG - ORIGIN_LAT_DEG) * math.pi / 180.0 * EARTH_RADIUS_M
TARGET_E_M = (
    (TARGET_LON_DEG - ORIGIN_LON_DEG)
    * math.pi
    / 180.0
    * EARTH_RADIUS_M
    * math.cos(math.radians(ORIGIN_LAT_DEG))
)

plt.rcParams.update(
    {
        "font.size": 9,
        "axes.titlesize": 10,
        "axes.labelsize": 9,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "legend.fontsize": 7.5,
        "figure.facecolor": "white",
    }
)


def plot_single_run(run_dir_str: str) -> str:
    run_dir = Path(run_dir_str)
    cfg = json.loads((run_dir / "config.json").read_text())
    m = json.loads((run_dir / "metrics.json").read_text())
    df = pd.read_csv(run_dir / "topics_summary.csv")

    t = df["time_s"].to_numpy()
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.2), dpi=130)

    # --- Panel 1: 2D Ground Track (East vs North) ---
    ax = axes[0, 0]
    ax.plot([0.0, TARGET_E_M], [0.0, TARGET_N_M], "--", color="#666666", lw=1.2, label="Desired track (100 m NE)")
    ax.plot(df["truth_e_m"], df["truth_n_m"], color="#1f77b4", lw=2.0, label="JSBSim ground truth")
    ax.plot(df["ekf_e_m"], df["ekf_n_m"], color="#ff7f0e", lw=1.2, ls="-.", alpha=0.9, label="PX4 EKF2 estimate")
    ax.scatter([0.0], [0.0], c="#2ca02c", s=65, marker="^", zorder=5, label="Launch (Lucerne center)")
    ax.scatter([TARGET_E_M], [TARGET_N_M], c="#d62728", s=80, marker="x", lw=2.0, zorder=6, label="Target land WP")
    ax.scatter([m["land_e_m"]], [m["land_n_m"]], c="#9467bd", s=50, marker="o", zorder=7, label=f"Touchdown (err={m['landing_radial_err_m']:.2f} m)")
    ax.add_patch(Circle((TARGET_E_M, TARGET_N_M), 2.0, fill=False, ec="#d62728", ls=":", lw=1.0, alpha=0.7))

    # Draw wind vector arrow in upper-left corner of map (non-overlapping for all 360 deg)
    ws = cfg["wind_speed_mps"]
    if ws > 0.05:
        scale = 9.0 / max(ws, 4.0)
        cx, cy = 8.0, 56.0
        dx, dy = cfg["wind_e_mps"] * scale, cfg["wind_n_mps"] * scale
        ax.annotate(
            "",
            xy=(cx + 0.5 * dx, cy + 0.5 * dy),
            xytext=(cx - 0.5 * dx, cy - 0.5 * dy),
            arrowprops=dict(arrowstyle="->", color="#0b8ca0", lw=2.2),
        )
        ax.text(
            cx,
            69.0,
            f"Wind {ws:.1f} m/s (to {cfg['wind_to_dir_deg']:.0f}°)",
            ha="center",
            va="center",
            fontsize=7.5,
            color="#0b7a88",
            bbox=dict(boxstyle="round,pad=0.25", fc="#eef9fb", ec="#17becf", alpha=0.9),
        )

    ax.set_xlabel("East from Launch [m]")
    ax.set_ylabel("North from Launch [m]")
    ax.set_title("2D Ground Track — Truth vs EKF2")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="lower right", framealpha=0.9)

    # --- Panel 2: Altitude AGL & Vertical Speed ---
    ax = axes[0, 1]
    if cfg["gust_dur_s"] > 0 and cfg["gust_speed_mps"] > 0.05:
        ax.axvspan(cfg["gust_at_s"], cfg["gust_at_s"] + cfg["gust_dur_s"], color="#ffd966", alpha=0.35, label=f"Gust +{cfg['gust_speed_mps']:.1f} m/s")
    ax.axhline(15.0, color="#666666", ls="--", lw=1.0, label="Cruise setpoint (15 m AGL)")
    ax.plot(t, df["truth_agl_m"], color="#1f77b4", lw=1.8, label="Truth AGL [m]")
    ax.plot(t, df["ekf_agl_m"], color="#ff7f0e", lw=1.2, ls="-.", label="EKF2 AGL [m]")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Altitude AGL [m]", color="#1f77b4")
    ax.set_title(f"Altitude Profile & Climb Rate (Peak={m['peak_agl_m']:.2f} m)")
    ax2 = ax.twinx()
    ax2.plot(t, -df["truth_vd_mps"], color="#2ca02c", lw=1.0, alpha=0.75, label="Climb rate (-vd) [m/s]")
    ax2.set_ylabel("Climb Rate [m/s]", color="#2ca02c")
    ax2.grid(False)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", framealpha=0.9)

    # --- Panel 3: Attitude & Per-Motor RPMs ---
    ax = axes[1, 0]
    if cfg["gust_dur_s"] > 0 and cfg["gust_speed_mps"] > 0.05:
        ax.axvspan(cfg["gust_at_s"], cfg["gust_at_s"] + cfg["gust_dur_s"], color="#ffd966", alpha=0.35)
    ax.plot(t, df["truth_roll_deg"], color="#1f77b4", lw=1.2, label="Roll [deg]")
    ax.plot(t, df["truth_pitch_deg"], color="#d62728", lw=1.2, label="Pitch [deg]")
    ax.plot(t, df["truth_tilt_deg"], color="#111111", lw=1.0, ls=":", label=f"Total tilt (max {m['max_tilt_deg']:.1f}°)")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Attitude [deg]")
    ax.set_title(f"Attitude & Motor RPMs (Peak RPM={m['max_rpm']:.0f})")
    ax2 = ax.twinx()
    for idx_m, col_m in enumerate(["rpm0", "rpm1", "rpm2", "rpm3"]):
        ax2.plot(t, df[col_m], lw=0.8, alpha=0.55, label=f"M{idx_m} RPM" if idx_m == 0 else None)
    rpm_mean = df[["rpm0", "rpm1", "rpm2", "rpm3"]].mean(axis=1)
    ax2.plot(t, rpm_mean, color="#9467bd", lw=1.3, label="Mean RPM")
    ax2.set_ylabel("Rotor Speed [RPM]", color="#9467bd")
    ax2.grid(False)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower left", framealpha=0.9, ncol=2)

    # --- Panel 4: Groundspeed, Cross-Track Error, EKF2 Error & Battery Power ---
    ax = axes[1, 1]
    if cfg["gust_dur_s"] > 0 and cfg["gust_speed_mps"] > 0.05:
        ax.axvspan(cfg["gust_at_s"], cfg["gust_at_s"] + cfg["gust_dur_s"], color="#ffd966", alpha=0.35)
    ax.plot(t, df["truth_groundspeed_mps"], color="#1f77b4", lw=1.5, label="Groundspeed [m/s]")
    ax.plot(t, df["cross_track_err_m"], color="#d62728", lw=1.2, label=f"Cross-track err [m] (max {m['max_abs_cross_track_err_m']:.2f})")
    ax.plot(t, df["ekf_pos_err_3d_m"], color="#ff7f0e", lw=1.1, label=f"EKF2 3D err [m] (RMSE {m['ekf_pos_3d_rmse_m']:.2f})")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Speed [m/s] / Error [m]")
    ax.set_title(f"Guidance, EKF2 Error & Power (Mean {m['mean_air_power_w']:.0f} W, {m['total_energy_wh']:.2f} Wh)")
    ax2 = ax.twinx()
    ax2.plot(t, df["bat_power_w"], color="#8c564b", lw=1.1, alpha=0.8, label="Battery Power [W]")
    ax2.set_ylabel("Electrical Power [W]", color="#8c564b")
    ax2.grid(False)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", framealpha=0.9)

    status_tag = "PASS" if m["success"] else "FAIL"
    fig.suptitle(
        f"Holybro X500 Lucerne Dry Lake 100 m Mission — {cfg['run_name']} [{status_tag}]  (seed={cfg['seed']})\n"
        f"mass={cfg['mass_kg']:.2f} kg | thrust={cfg['thrust_scale']:.3f}× | SOC0={cfg['init_soc']*100:.0f}% | "
        f"hdg0={cfg['init_heading_deg']:+.1f}° | wind={cfg['wind_speed_mps']:.1f} m/s @ {cfg['wind_to_dir_deg']:.0f}° | "
        f"gust=+{cfg['gust_speed_mps']:.1f} m/s | GNSS×{cfg['gnss_noise_scale']:.2f}",
        fontsize=9.5,
        fontweight="bold",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = run_dir / "flight_path.png"
    fig.savefig(out_png)
    plt.close(fig)
    return cfg["run_name"]


def generate_overview_plots(mc_dir: Path, df: pd.DataFrame, stats: dict[str, Any]) -> None:
    ov_dir = mc_dir / "overview_plots"
    ov_dir.mkdir(parents=True, exist_ok=True)
    runs_dir = mc_dir / "runs"

    # Pre-load compact 10 Hz tracks for all runs
    tracks: list[tuple[dict[str, Any], pd.DataFrame]] = []
    for _, row in df.iterrows():
        tdf = pd.read_csv(runs_dir / row["run_name"] / "topics_summary.csv", usecols=["time_s", "truth_n_m", "truth_e_m", "truth_agl_m", "ekf_pos_err_3d_m"])
        tracks.append((row.to_dict(), tdf))

    cmap = plt.cm.viridis
    w_norm = plt.Normalize(vmin=0.0, vmax=max(8.0, float(df["wind_speed_mps"].max())))

    # --- Overview 1: All Flight Paths 2D ---
    fig, ax = plt.subplots(figsize=(9.5, 8.2), dpi=150)
    for row, tdf in tracks:
        color = cmap(w_norm(row["wind_speed_mps"]))
        ax.plot(tdf["truth_e_m"], tdf["truth_n_m"], color=color, lw=0.85, alpha=0.55)
    ax.plot([0.0, TARGET_E_M], [0.0, TARGET_N_M], "--", color="#111111", lw=1.6, label="Desired track (100.00 m NE)")
    ax.scatter([0.0], [0.0], c="#2ca02c", s=90, marker="^", zorder=6, label="Launch (34.495000° N, -116.955000° W)")
    ax.scatter([TARGET_E_M], [TARGET_N_M], c="#d62728", s=100, marker="x", lw=2.2, zorder=7, label="Target land WP (34.495636° N, -116.954228° W)")
    cep50 = stats["monte_carlo"]["cep50_m"]
    cep95 = stats["monte_carlo"]["cep95_m"]
    ax.add_patch(Circle((TARGET_E_M, TARGET_N_M), cep95, fill=False, ec="#d62728", ls="--", lw=1.3, label=f"CEP95 = {cep95:.2f} m"))
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=w_norm)
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax, pad=0.02)
    cbar.set_label("Steady Wind Speed [m/s]")
    ax.set_xlabel("East from Launch [m]")
    ax.set_ylabel("North from Launch [m]")
    ax.set_title(f"Lucerne Dry Lake 100 m Mission — All {len(df)} Monte Carlo Ground Tracks (JSBSim Truth)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="upper left", framealpha=0.92)
    fig.tight_layout()
    fig.savefig(ov_dir / "01_all_flight_paths_2d.png")
    plt.close(fig)

    # --- Overview 2: All Altitude Profiles + Percentile Envelope ---
    fig, ax = plt.subplots(figsize=(10.5, 5.5), dpi=150)
    t_common = np.arange(0.0, float(df["sim_end_s"].max()) + 0.1, 0.2)
    agl_mat = np.full((len(tracks), len(t_common)), np.nan)
    for i, (row, tdf) in enumerate(tracks):
        color = cmap(w_norm(row["wind_speed_mps"]))
        ax.plot(tdf["time_s"], tdf["truth_agl_m"], color=color, lw=0.6, alpha=0.35)
        agl_mat[i, :] = np.interp(t_common, tdf["time_s"], tdf["truth_agl_m"], left=0.0, right=0.0)
    p05 = np.nanpercentile(agl_mat, 5, axis=0)
    p50 = np.nanpercentile(agl_mat, 50, axis=0)
    p95 = np.nanpercentile(agl_mat, 95, axis=0)
    ax.fill_between(t_common, p05, p95, color="#1f77b4", alpha=0.18, label="5th–95th percentile band")
    ax.plot(t_common, p50, color="#111111", lw=2.0, label="Median altitude profile")
    ax.axhline(15.0, color="#d62728", ls="--", lw=1.2, label="Mission cruise altitude (15 m AGL)")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Altitude AGL [m]")
    ax.set_title(f"Altitude Profiles Across All {len(df)} Monte Carlo Flights (Lucerne Elev. 868 m MSL)")
    ax.legend(loc="upper right", framealpha=0.92)
    fig.tight_layout()
    fig.savefig(ov_dir / "02_all_altitude_profiles.png")
    plt.close(fig)

    # --- Overview 3: Landing Dispersion Bullseye + Histograms ---
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 5.5), dpi=150)
    ax = axes[0]
    de = df["land_e_m"] - TARGET_E_M
    dn = df["land_n_m"] - TARGET_N_M
    sc = ax.scatter(de, dn, c=df["wind_speed_mps"], cmap=cmap, norm=w_norm, s=36, edgecolors="k", lw=0.4, alpha=0.9)
    ax.scatter([0.0], [0.0], c="#d62728", s=110, marker="+", lw=2.2, zorder=8, label="Target WP")
    cep90 = stats["monte_carlo"]["cep90_m"]
    for rad_c, lbl, ls_c, col_c in [
        (cep50, f"CEP50 = {cep50:.2f} m", "-", "#2ca02c"),
        (cep90, f"CEP90 = {cep90:.2f} m", "--", "#ff7f0e"),
        (cep95, f"CEP95 = {cep95:.2f} m", ":", "#d62728"),
    ]:
        ax.add_patch(Circle((0.0, 0.0), rad_c, fill=False, ec=col_c, ls=ls_c, lw=1.5, label=lbl))
    lim = max(0.8, float(df["landing_radial_err_m"].max()) * 1.15)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.set_xlabel("Landing ΔEast from Target [m]")
    ax.set_ylabel("Landing ΔNorth from Target [m]")
    ax.set_title("Touchdown Dispersion Relative to Target Land WP")
    ax.legend(loc="upper right", framealpha=0.92)
    cbar = fig.colorbar(sc, ax=ax, pad=0.02)
    cbar.set_label("Steady Wind Speed [m/s]")

    ax = axes[1]
    ax.hist(df["landing_radial_err_m"], bins=20, color="#1f77b4", edgecolor="white", alpha=0.82, label="Radial error")
    ax.axvline(cep50, color="#2ca02c", lw=1.8, ls="-", label=f"CEP50 ({cep50:.2f} m)")
    ax.axvline(cep95, color="#d62728", lw=1.8, ls="--", label=f"CEP95 ({cep95:.2f} m)")
    ax.set_xlabel("Landing Radial Error [m]")
    ax.set_ylabel("Number of Runs")
    ax.set_title(f"Landing Radial Error Distribution (mean={df['landing_radial_err_m'].mean():.2f} m, max={df['landing_radial_err_m'].max():.2f} m)")
    ax.legend(framealpha=0.92)
    fig.tight_layout()
    fig.savefig(ov_dir / "03_landing_dispersion.png")
    plt.close(fig)

    # --- Overview 4: Wind & Perturbation Sensitivity ---
    fig, axes = plt.subplots(2, 2, figsize=(12.0, 8.8), dpi=150)
    sc1 = axes[0, 0].scatter(df["wind_speed_mps"], df["landing_radial_err_m"], c=df["gnss_noise_scale"], cmap="plasma", s=34, alpha=0.85)
    axes[0, 0].set_xlabel("Steady Wind Speed [m/s]")
    axes[0, 0].set_ylabel("Landing Radial Error [m]")
    axes[0, 0].set_title("Landing Accuracy vs Wind (color = GNSS noise scale)")
    fig.colorbar(sc1, ax=axes[0, 0], label="GNSS Noise Scale")

    sc2 = axes[0, 1].scatter(df["crosswind_mps"].abs(), df["max_abs_cross_track_err_m"], c=df["gust_speed_mps"], cmap="inferno", s=34, alpha=0.85)
    axes[0, 1].set_xlabel("|Steady Crosswind| [m/s]")
    axes[0, 1].set_ylabel("Max |Cross-Track Error| [m]")
    axes[0, 1].set_title("Cross-Track Excursion vs Crosswind (color = Gust speed)")
    fig.colorbar(sc2, ax=axes[0, 1], label="Gust Speed [m/s]")

    sc3 = axes[1, 0].scatter(df["wind_speed_mps"], df["max_tilt_deg"], c=-df["tailwind_mps"], cmap="coolwarm", s=34, alpha=0.85)
    axes[1, 0].set_xlabel("Steady Wind Speed [m/s]")
    axes[1, 0].set_ylabel("Peak Tilt Angle [deg]")
    axes[1, 0].set_title("Peak Tilt vs Wind (color = Headwind component [m/s])")
    fig.colorbar(sc3, ax=axes[1, 0], label="Headwind (+ = opposing) [m/s]")

    sc4 = axes[1, 1].scatter(df["tailwind_mps"], df["flight_duration_s"], c=df["mass_kg"], cmap="viridis", s=34, alpha=0.85)
    axes[1, 1].set_xlabel("Tailwind Component (+ = with track, - = headwind) [m/s]")
    axes[1, 1].set_ylabel("Airborne Flight Duration [s]")
    axes[1, 1].set_title("Flight Duration vs Along-Track Wind (color = Mass)")
    fig.colorbar(sc4, ax=axes[1, 1], label="Vehicle Mass [kg]")

    fig.suptitle(f"Environmental & Parametric Sensitivity Across {len(df)} Runs", fontsize=11.5, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(ov_dir / "04_wind_vs_performance.png")
    plt.close(fig)

    # --- Overview 5: EKF2 vs JSBSim Truth Accuracy ---
    fig, axes = plt.subplots(2, 2, figsize=(12.0, 8.2), dpi=150)
    axes[0, 0].hist(df["ekf_horiz_rmse_m"], bins=20, color="#1f77b4", edgecolor="white", alpha=0.85)
    axes[0, 0].set_xlabel("EKF2 Horizontal Position RMSE [m]")
    axes[0, 0].set_ylabel("Runs")
    axes[0, 0].set_title(f"EKF2 Horizontal RMSE (median={df['ekf_horiz_rmse_m'].median():.3f} m)")

    axes[0, 1].hist(df["ekf_alt_rmse_m"], bins=20, color="#ff7f0e", edgecolor="white", alpha=0.85)
    axes[0, 1].set_xlabel("EKF2 Altitude RMSE [m]")
    axes[0, 1].set_ylabel("Runs")
    axes[0, 1].set_title(f"EKF2 Altitude RMSE (median={df['ekf_alt_rmse_m'].median():.3f} m)")

    axes[1, 0].hist(df["ekf_roll_rmse_deg"], bins=20, color="#2ca02c", alpha=0.65, label=f"Roll (med {df['ekf_roll_rmse_deg'].median():.2f}°)")
    axes[1, 0].hist(df["ekf_pitch_rmse_deg"], bins=20, color="#d62728", alpha=0.55, label=f"Pitch (med {df['ekf_pitch_rmse_deg'].median():.2f}°)")
    axes[1, 0].set_xlabel("EKF2 Roll / Pitch RMSE [deg]")
    axes[1, 0].set_ylabel("Runs")
    axes[1, 0].set_title("EKF2 Tilt Attitude Estimation Error")
    axes[1, 0].legend()

    axes[1, 1].scatter(df["gnss_noise_scale"], df["ekf_pos_3d_rmse_m"], c=df["wind_speed_mps"], cmap=cmap, norm=w_norm, s=34, alpha=0.85)
    axes[1, 1].set_xlabel("GNSS Noise Scale Factor")
    axes[1, 1].set_ylabel("EKF2 3D Position RMSE [m]")
    axes[1, 1].set_title("EKF2 3D Position Error vs GNSS Noise Scale")

    fig.suptitle(f"PX4 EKF2 Estimator Accuracy vs JSBSim Ground Truth ({len(df)} Runs)", fontsize=11.5, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(ov_dir / "05_ekf2_vs_truth_error.png")
    plt.close(fig)

    # --- Overview 6: Propulsion & Battery Performance ---
    fig, axes = plt.subplots(2, 2, figsize=(12.0, 8.2), dpi=150)
    sc = axes[0, 0].scatter(df["mass_kg"], df["mean_air_power_w"], c=df["wind_speed_mps"], cmap=cmap, norm=w_norm, s=34, alpha=0.85)
    axes[0, 0].set_xlabel("Vehicle Mass [kg]")
    axes[0, 0].set_ylabel("Mean Airborne Electrical Power [W]")
    axes[0, 0].set_title("Airborne Power vs Mass (color = Wind speed)")
    fig.colorbar(sc, ax=axes[0, 0], label="Wind [m/s]")

    sc = axes[0, 1].scatter(df["wind_speed_mps"], df["total_energy_wh"], c=df["mass_kg"], cmap="plasma", s=34, alpha=0.85)
    axes[0, 1].set_xlabel("Steady Wind Speed [m/s]")
    axes[0, 1].set_ylabel("Total Mission Energy [Wh]")
    axes[0, 1].set_title(f"Mission Energy Consumption (mean={df['total_energy_wh'].mean():.2f} Wh)")
    fig.colorbar(sc, ax=axes[0, 1], label="Mass [kg]")

    sc = axes[1, 0].scatter(df["init_soc"] * 100.0, df["min_bat_v"], c=df["peak_power_w"], cmap="inferno", s=34, alpha=0.85)
    axes[1, 0].set_xlabel("Initial Battery SOC [%]")
    axes[1, 0].set_ylabel("Minimum Loaded Battery Voltage [V]")
    axes[1, 0].set_title("Battery Voltage Sag Envelope (4S 5200 mAh)")
    fig.colorbar(sc, ax=axes[1, 0], label="Peak Power [W]")

    sc = axes[1, 1].scatter(df["thrust_scale"], df["max_rpm"], c=df["wind_speed_mps"], cmap=cmap, norm=w_norm, s=34, alpha=0.85)
    axes[1, 1].set_xlabel("Propulsion Thrust Scale Factor")
    axes[1, 1].set_ylabel("Peak Rotor Speed [RPM]")
    axes[1, 1].set_title("Peak Rotor RPM Margin vs Thrust Scale & Wind")
    fig.colorbar(sc, ax=axes[1, 1], label="Wind [m/s]")

    fig.suptitle(f"Holybro X500 Propulsion & 4S Battery Envelope ({len(df)} Runs)", fontsize=11.5, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(ov_dir / "06_power_and_battery.png")
    plt.close(fig)


def write_readme(mc_dir: Path, df: pd.DataFrame, stats: dict[str, Any]) -> None:
    mc = stats["monte_carlo"]
    ms = stats["mission"]
    mt = stats["metrics"]

    best_land = df.loc[df["landing_radial_err_m"].idxmin()]
    worst_land = df.loc[df["landing_radial_err_m"].idxmax()]
    max_wind = df.loc[df["wind_speed_mps"].idxmax()]
    max_tilt = df.loc[df["max_tilt_deg"].idxmax()]
    max_cte = df.loc[df["max_abs_cross_track_err_m"].idxmax()]
    max_energy = df.loc[df["total_energy_wh"].idxmax()]
    min_volt = df.loc[df["min_bat_v"].idxmin()]

    lines = [
        f"# Holybro X500 V2 — Lucerne Dry Lake 100 m Monte Carlo Campaign ({mc['total_runs']} Deterministic Runs)",
        "",
        "## Mission Profile",
        f"- **Site:** {ms['site']}",
        f"- **Launch Point:** `{ms['launch_lat_deg']:.7f}° N, {ms['launch_lon_deg']:.7f}° W` (`{ms['elevation_msl_m']:.0f} m MSL`)",
        f"- **Land Point:** `{ms['target_lat_deg']:.7f}° N, {ms['target_lon_deg']:.7f}° W` (`{ms['nominal_distance_m']:.2f} m` at `{ms['desired_track_bearing_deg']:.1f}°` true bearing NE)",
        f"- **Flight Plan:** Takeoff to `+{ms['cruise_alt_agl_m']:.0f} m AGL` → Cruise `100 m NE` → Autonomous Land & Auto-Disarm ([lucerne_100m_land.plan](mission/lucerne_100m_land.plan))",
        f"- **Determinism:** `PX4_SIM_DETERMINISTIC=1` lockstep (`250 Hz` / `4 ms` tick, `4×` JSBSim substeps = `1 kHz` physics, `seed = 1000 + run_id`, master MC seed `{mc['mc_seed']}`)",
        "",
        "## Perturbation Distributions",
        "- **Run 001:** Nominal calm reference (`0 m/s` wind, `2.00 kg`, `1.00×` thrust, `100%` SOC, `0°` heading, `1.00×` GNSS noise)",
        "- **Runs 002–{n:03d}:**".format(n=mc["total_runs"]),
        "  - Steady horizontal wind: `Uniform(0.0, 8.0) m/s`, direction `Uniform(0, 360)°`, vertical draft `Normal(0, 0.35) m/s` clipped `[-1.0, 1.0]`",
        "  - Mid-flight convective gust: start `Uniform(16, 28) s`, duration `Uniform(3, 8) s`, amplitude `Uniform(0.0, 3.5) m/s`, random azimuth",
        "  - Airframe mass: `Normal(2.00, 0.05) kg` clipped `[1.85, 2.20] kg`",
        "  - Propulsion thrust scale: `Normal(1.00, 0.025)` clipped `[0.93, 1.07]`",
        "  - Initial battery SOC: `Uniform(70%, 100%)`",
        "  - Initial heading offset: `Uniform(-15°, +15°)`",
        "  - GNSS noise scale: `Uniform(0.70×, 1.50×)`",
        "",
        "## Aggregate Results",
        f"- **Mission Success Rate:** **{mc['successful_runs']} / {mc['total_runs']} ({mc['success_rate_pct']:.1f}%)**",
        f"- **Landing Precision:** **CEP50 = `{mc['cep50_m']:.3f} m`**, **CEP90 = `{mc['cep90_m']:.3f} m`**, **CEP95 = `{mc['cep95_m']:.3f} m`**",
        "",
        "| Metric | Mean | Std | p05 | Median (p50) | p95 | Min | Max |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    metric_labels = [
        ("landing_radial_err_m", "Landing radial error [m]"),
        ("landing_along_track_err_m", "Landing along-track error [m]"),
        ("landing_cross_track_err_m", "Landing cross-track error [m]"),
        ("max_abs_cross_track_err_m", "Max |cross-track error| [m]"),
        ("flight_duration_s", "Airborne flight duration [s]"),
        ("peak_agl_m", "Peak altitude AGL [m]"),
        ("max_groundspeed_mps", "Max groundspeed [m/s]"),
        ("max_tilt_deg", "Peak tilt angle [deg]"),
        ("max_rpm", "Peak rotor speed [RPM]"),
        ("mean_air_power_w", "Mean airborne power [W]"),
        ("total_energy_wh", "Total mission energy [Wh]"),
        ("min_bat_v", "Min loaded battery voltage [V]"),
        ("ekf_pos_3d_rmse_m", "EKF2 3D position RMSE [m]"),
        ("ekf_horiz_rmse_m", "EKF2 horizontal RMSE [m]"),
        ("ekf_alt_rmse_m", "EKF2 altitude RMSE [m]"),
        ("ekf_roll_rmse_deg", "EKF2 roll RMSE [deg]"),
        ("ekf_pitch_rmse_deg", "EKF2 pitch RMSE [deg]"),
        ("ekf_heading_rmse_deg", "EKF2 heading RMSE [deg]"),
    ]
    for key, label in metric_labels:
        s = mt[key]
        lines.append(
            f"| {label} | {s['mean']:.3f} | {s['std']:.3f} | {s['p05']:.3f} | {s['p50']:.3f} | {s['p95']:.3f} | {s['min']:.3f} | {s['max']:.3f} |"
        )

    lines.extend(
        [
            "",
            "## Overview Plots",
            "- [01 — All 120 Flight Paths (2D Ground Track)](overview_plots/01_all_flight_paths_2d.png)",
            "- [02 — All Altitude Profiles & Percentile Envelope](overview_plots/02_all_altitude_profiles.png)",
            "- [03 — Landing Dispersion Bullseye & Error Histogram](overview_plots/03_landing_dispersion.png)",
            "- [04 — Wind & Perturbation Sensitivity](overview_plots/04_wind_vs_performance.png)",
            "- [05 — PX4 EKF2 Estimator Accuracy vs JSBSim Truth](overview_plots/05_ekf2_vs_truth_error.png)",
            "- [06 — Propulsion & 4S Battery Performance Envelope](overview_plots/06_power_and_battery.png)",
            "",
            "## Notable Runs",
            f"- **Nominal calm reference:** [run_001](runs/run_001/flight_path.png) (`err={df.iloc[0]['landing_radial_err_m']:.3f} m`, `energy={df.iloc[0]['total_energy_wh']:.2f} Wh`)",
            f"- **Best landing accuracy:** [{best_land['run_name']}](runs/{best_land['run_name']}/flight_path.png) (`err={best_land['landing_radial_err_m']:.3f} m`, `wind={best_land['wind_speed_mps']:.1f} m/s`)",
            f"- **Worst landing accuracy:** [{worst_land['run_name']}](runs/{worst_land['run_name']}/flight_path.png) (`err={worst_land['landing_radial_err_m']:.3f} m`, `wind={worst_land['wind_speed_mps']:.1f} m/s`, `GNSS×{worst_land['gnss_noise_scale']:.2f}`)",
            f"- **Strongest steady wind:** [{max_wind['run_name']}](runs/{max_wind['run_name']}/flight_path.png) (`wind={max_wind['wind_speed_mps']:.2f} m/s`, `tilt={max_wind['max_tilt_deg']:.1f}°`, `err={max_wind['landing_radial_err_m']:.3f} m`)",
            f"- **Highest peak tilt:** [{max_tilt['run_name']}](runs/{max_tilt['run_name']}/flight_path.png) (`tilt={max_tilt['max_tilt_deg']:.2f}°`, `wind={max_tilt['wind_speed_mps']:.2f} m/s`, `gust=+{max_tilt['gust_speed_mps']:.2f} m/s`)",
            f"- **Largest cross-track excursion:** [{max_cte['run_name']}](runs/{max_cte['run_name']}/flight_path.png) (`max CTE={max_cte['max_abs_cross_track_err_m']:.2f} m`, `crosswind={max_cte['crosswind_mps']:+.2f} m/s`)",
            f"- **Highest mission energy:** [{max_energy['run_name']}](runs/{max_energy['run_name']}/flight_path.png) (`{max_energy['total_energy_wh']:.2f} Wh`, `mass={max_energy['mass_kg']:.2f} kg`, `wind={max_energy['wind_speed_mps']:.2f} m/s`)",
            f"- **Lowest loaded voltage:** [{min_volt['run_name']}](runs/{min_volt['run_name']}/flight_path.png) (`{min_volt['min_bat_v']:.2f} V`, `SOC0={min_volt['init_soc']*100:.1f}%`)",
            "",
            "## Per-Run Artifacts (`runs/run_XXX/`)",
            "Every run directory contains:",
            "- `flight_path.png` — 4-panel flight path, altitude/climb, attitude/RPMs, and guidance/EKF2/power dashboard",
            "- `topics_summary.csv` — 10 Hz time-aligned table merging JSBSim truth + PX4 ULog topics (`vehicle_local_position`, `vehicle_attitude`, `vehicle_angular_velocity`, `actuator_motors`, `hover_thrust_estimate`, `battery_status`, `estimator_innovation_test_ratios`, `vehicle_status`, `vehicle_land_detected`, `mission_result`)",
            "- `state_trace.csv` — Full 250 Hz JSBSim ground-truth state trace",
            "- `fg_trace.fgfdm` — FlightGear binary replay file (`./build/fg_replay --input runs/run_XXX/fg_trace.fgfdm`)",
            "- `flight.ulg.gz` — Full gzip-compressed PX4 ULog",
            "- `config.json` & `metrics.json` — Exact perturbation values, reproduction CLI, and summary metrics",
            "",
            "## Complete Run Index",
            "| Run | Status | Wind [m/s] | Gust [m/s] | Mass [kg] | Thrust | SOC0 [%] | Land Err [m] | Max CTE [m] | Peak Tilt [°] | EKF2 3D RMSE [m] | Energy [Wh] | Plot | Topics |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|",
        ]
    )

    for _, r in df.iterrows():
        rn = r["run_name"]
        st = "PASS" if int(r["success"]) == 1 else "FAIL"
        lines.append(
            f"| {rn} | {st} | {r['wind_speed_mps']:.2f} | {r['gust_speed_mps']:.2f} | "
            f"{r['mass_kg']:.2f} | {r['thrust_scale']:.3f} | {r['init_soc']*100:.0f} | "
            f"{r['landing_radial_err_m']:.3f} | {r['max_abs_cross_track_err_m']:.2f} | "
            f"{r['max_tilt_deg']:.1f} | {r['ekf_pos_3d_rmse_m']:.3f} | {r['total_energy_wh']:.2f} | "
            f"[plot](runs/{rn}/flight_path.png) | [csv](runs/{rn}/topics_summary.csv) |"
        )

    (mc_dir / "README.md").write_text("\n".join(lines) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate per-run plots, overview plots, and README for Lucerne MC")
    parser.add_argument("--mc-dir", required=True, help="Monte Carlo output directory")
    parser.add_argument("--workers", type=int, default=min(6, os.cpu_count() or 4), help="Parallel plot workers")
    args = parser.parse_args()

    mc_dir = Path(args.mc_dir).resolve()
    df = pd.read_csv(mc_dir / "summary.csv")
    stats = json.loads((mc_dir / "summary_stats.json").read_text())
    runs_dir = mc_dir / "runs"

    t0 = time.monotonic()
    run_dirs = [str(runs_dir / rn) for rn in df["run_name"]]
    print(f"[PLOT] Rendering {len(run_dirs)} per-run 4-panel flight path dashboards (workers={args.workers})...", flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as pool:
        done = 0
        for _ in pool.map(plot_single_run, run_dirs):
            done += 1
            if done % 30 == 0 or done == len(run_dirs):
                print(f"[PLOT]   per-run plots: {done}/{len(run_dirs)} ({time.monotonic() - t0:.1f}s)", flush=True)

    print("[PLOT] Rendering 6 aggregate Monte Carlo overview plots...", flush=True)
    generate_overview_plots(mc_dir, df, stats)

    print("[PLOT] Writing campaign README.md index...", flush=True)
    write_readme(mc_dir, df, stats)
    print(f"[PLOT] Done in {time.monotonic() - t0:.1f}s -> {mc_dir}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
