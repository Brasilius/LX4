#!/usr/bin/env python3
"""Parallel deterministic Monte Carlo runner for the Lucerne Dry Lake 100 m X500 mission.

Each run executes the full JSBSim + PX4 SITL deterministic lockstep loop inside its
own isolated PX4 instance slot (-i <slot>, TCP 4560+<slot>), extracts a 10 Hz aligned
ULog + truth topic table (`topics_summary.csv`), computes per-run flight/EKF2/power
metrics (`metrics.json`), compresses the full ULog (`flight.ulg.gz`), and aggregates
all runs into `summary.csv` and `summary_stats.json`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import gzip
import json
import math
import os
import queue
import shutil
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd
from pyulog import ULog

# Lucerne Dry Lake, CA mission geometry (matches missions/lucerne_100m_land.plan)
ORIGIN_LAT_DEG = 34.4950000
ORIGIN_LON_DEG = -116.9550000
ORIGIN_ALT_MSL_M = 868.0
TARGET_LAT_DEG = 34.4956359
TARGET_LON_DEG = -116.9542279
CRUISE_ALT_AGL_M = 15.0
EARTH_RADIUS_M = 6371000.0  # Matches PX4 CONSTANTS_RADIUS_OF_EARTH
LUCERNE_MAG_NED = "0.233,0.047,0.405"  # WMM2025 at Lucerne Dry Lake (Gauss)

TARGET_N_M = (TARGET_LAT_DEG - ORIGIN_LAT_DEG) * math.pi / 180.0 * EARTH_RADIUS_M
TARGET_E_M = (
    (TARGET_LON_DEG - ORIGIN_LON_DEG)
    * math.pi
    / 180.0
    * EARTH_RADIUS_M
    * math.cos(math.radians(ORIGIN_LAT_DEG))
)
NOMINAL_DIST_M = math.hypot(TARGET_N_M, TARGET_E_M)
TRACK_UNIT_N = TARGET_N_M / NOMINAL_DIST_M
TRACK_UNIT_E = TARGET_E_M / NOMINAL_DIST_M
# Right-hand perpendicular to desired track (positive = right / SE of 45 deg NE track)
PERP_UNIT_N = -TRACK_UNIT_E
PERP_UNIT_E = TRACK_UNIT_N


@dataclass
class RunConfig:
    run_id: int
    run_name: str
    seed: int
    wind_speed_mps: float
    wind_to_dir_deg: float  # Direction wind vector blows TOWARD (deg CW from true North)
    wind_n_mps: float
    wind_e_mps: float
    wind_d_mps: float
    gust_at_s: float
    gust_dur_s: float
    gust_speed_mps: float
    gust_to_dir_deg: float
    gust_n_mps: float
    gust_e_mps: float
    gust_d_mps: float
    mass_kg: float
    thrust_scale: float
    init_soc: float
    init_heading_deg: float
    gnss_noise_scale: float
    repro_cmd: str = ""


def generate_configs(num_runs: int, mc_seed: int) -> list[RunConfig]:
    rng = np.random.default_rng(mc_seed)
    configs: list[RunConfig] = []

    for idx in range(1, num_runs + 1):
        # Run 1 is the exact nominal calm baseline for clean reference comparison
        if idx == 1:
            wind_speed = 0.0
            wind_dir = 0.0
            wind_d = 0.0
            gust_at = 22.0
            gust_dur = 0.0
            gust_speed = 0.0
            gust_dir = 0.0
            gust_d = 0.0
            mass_kg = 2.00
            thrust_scale = 1.00
            init_soc = 1.00
            init_hdg = 0.0
            gnss_scale = 1.00
        else:
            # Steady wind across realistic Lucerne Dry Lake desert conditions (0 to 8.0 m/s)
            wind_speed = float(rng.uniform(0.0, 8.0))
            wind_dir = float(rng.uniform(0.0, 360.0))
            wind_d = float(np.clip(rng.normal(0.0, 0.35), -1.0, 1.0))

            # Mid-flight convective desert gust pulse
            gust_at = float(rng.uniform(16.0, 28.0))
            gust_dur = float(rng.uniform(3.0, 8.0))
            gust_speed = float(rng.uniform(0.0, 3.5))
            gust_dir = float(rng.uniform(0.0, 360.0))
            gust_d = float(np.clip(rng.normal(0.0, 0.25), -0.6, 0.6))

            # Vehicle & environment parametric uncertainties
            mass_kg = float(np.clip(rng.normal(2.00, 0.05), 1.85, 2.20))
            thrust_scale = float(np.clip(rng.normal(1.00, 0.025), 0.93, 1.07))
            init_soc = float(rng.uniform(0.70, 1.00))
            init_hdg = float(rng.uniform(-15.0, 15.0))
            gnss_scale = float(rng.uniform(0.70, 1.50))

        wind_n = wind_speed * math.cos(math.radians(wind_dir))
        wind_e = wind_speed * math.sin(math.radians(wind_dir))
        gust_n = gust_speed * math.cos(math.radians(gust_dir))
        gust_e = gust_speed * math.sin(math.radians(gust_dir))

        seed = 1000 + idx
        run_name = f"run_{idx:03d}"
        repro = (
            f"./scripts/run_sim.sh"
            f" --scenario scenarios/lucerne_mission_100m.json"
            f" --init init_lucerne.xml"
            f" --dataman missions/lucerne_100m_land.dataman"
            f" --seed {seed} --output-dir out/repro_{run_name} --no-fg-udp --"
            f" --mag-ned {LUCERNE_MAG_NED}"
            f" --wind-ned {wind_n:.4f},{wind_e:.4f},{wind_d:.4f}"
            f" --gust-at-s {gust_at:.2f} --gust-dur-s {gust_dur:.2f}"
            f" --gust-ned {gust_n:.4f},{gust_e:.4f},{gust_d:.4f}"
            f" --mass-kg {mass_kg:.4f} --thrust-scale {thrust_scale:.4f}"
            f" --init-soc {init_soc:.4f} --init-yaw-deg {init_hdg:.3f}"
            f" --gnss-noise-scale {gnss_scale:.4f} --stop-on-disarm"
        )

        configs.append(
            RunConfig(
                run_id=idx,
                run_name=run_name,
                seed=seed,
                wind_speed_mps=round(wind_speed, 4),
                wind_to_dir_deg=round(wind_dir, 2),
                wind_n_mps=round(wind_n, 4),
                wind_e_mps=round(wind_e, 4),
                wind_d_mps=round(wind_d, 4),
                gust_at_s=round(gust_at, 2),
                gust_dur_s=round(gust_dur, 2),
                gust_speed_mps=round(gust_speed, 4),
                gust_to_dir_deg=round(gust_dir, 2),
                gust_n_mps=round(gust_n, 4),
                gust_e_mps=round(gust_e, 4),
                gust_d_mps=round(gust_d, 4),
                mass_kg=round(mass_kg, 4),
                thrust_scale=round(thrust_scale, 4),
                init_soc=round(init_soc, 4),
                init_heading_deg=round(init_hdg, 3),
                gnss_noise_scale=round(gnss_scale, 4),
                repro_cmd=repro,
            )
        )
    return configs


def quat_to_euler(w: np.ndarray, x: np.ndarray, y: np.ndarray, z: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Convert quaternion (w, x, y, z) to ZYX Euler (roll, pitch, heading) in radians."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = np.arcsin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def wrap_pi(angle: np.ndarray) -> np.ndarray:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def sample_topic(ulog: ULog, name: str, multi_id: int = 0) -> dict[str, np.ndarray] | None:
    for d in ulog.data_list:
        if d.name == name and d.multi_id == multi_id:
            return d.data
    return None


def interp_series(t_grid: np.ndarray, t_src: np.ndarray, vals: np.ndarray, fill: float = float("nan")) -> np.ndarray:
    if len(t_src) == 0:
        return np.full_like(t_grid, fill, dtype=float)
    if len(t_src) == 1:
        return np.full_like(t_grid, float(vals[0]), dtype=float)
    return np.interp(t_grid, t_src, vals.astype(float), left=float(vals[0]), right=float(vals[-1]))


def step_hold_series(t_grid: np.ndarray, t_src: np.ndarray, vals: np.ndarray, fill: float = float("nan")) -> np.ndarray:
    if len(t_src) == 0:
        return np.full_like(t_grid, fill, dtype=float)
    idx = np.searchsorted(t_src, t_grid, side="right") - 1
    idx = np.clip(idx, 0, len(vals) - 1)
    return vals[idx].astype(float)


def extract_topics_and_metrics(run_dir: Path, cfg: RunConfig) -> dict[str, Any]:
    trace_path = run_dir / "state_trace.csv"
    ulg_path = run_dir / "flight.ulg"
    if not trace_path.exists():
        raise FileNotFoundError(f"Missing {trace_path}")
    if not ulg_path.exists():
        raise FileNotFoundError(f"Missing {ulg_path}")

    df = pd.read_csv(trace_path)
    t_truth = df["time_us"].to_numpy(dtype=float) * 1e-6
    lat = df["lat_deg"].to_numpy(dtype=float)
    lon = df["lon_deg"].to_numpy(dtype=float)
    alt_msl = df["alt_msl_m"].to_numpy(dtype=float)
    alt0 = float(alt_msl[0])
    agl = alt_msl - alt0

    n_truth = (lat - ORIGIN_LAT_DEG) * math.pi / 180.0 * EARTH_RADIUS_M
    e_truth = (lon - ORIGIN_LON_DEG) * math.pi / 180.0 * EARTH_RADIUS_M * math.cos(math.radians(ORIGIN_LAT_DEG))
    d_truth = -agl

    vn_truth = df["vn_mps"].to_numpy(dtype=float)
    ve_truth = df["ve_mps"].to_numpy(dtype=float)
    vd_truth = df["vd_mps"].to_numpy(dtype=float)
    gs_truth = np.hypot(vn_truth, ve_truth)

    roll_truth_deg = np.degrees(wrap_pi(df["phi_rad"].to_numpy(dtype=float)))
    pitch_truth_deg = np.degrees(wrap_pi(df["theta_rad"].to_numpy(dtype=float)))
    hdg_truth_deg = np.degrees(wrap_pi(df["psi_rad"].to_numpy(dtype=float)))
    tilt_deg = np.degrees(np.hypot(wrap_pi(df["phi_rad"].to_numpy(dtype=float)), wrap_pi(df["theta_rad"].to_numpy(dtype=float))))

    rpm_mat = df[["rpm0", "rpm1", "rpm2", "rpm3"]].to_numpy(dtype=float)
    rpm_mean = rpm_mat.mean(axis=1)
    cmd_mat = df[["cmd0", "cmd1", "cmd2", "cmd3"]].to_numpy(dtype=float)
    cmd_mean = cmd_mat.mean(axis=1)
    bat_v = df["bat_v"].to_numpy(dtype=float)
    bat_a = df["bat_a"].to_numpy(dtype=float)
    bat_w = bat_v * bat_a
    bat_soc = df["bat_soc"].to_numpy(dtype=float)
    armed = df["armed"].to_numpy(dtype=int)

    # Load PX4 ULog topics
    ulog = ULog(str(ulg_path))
    lpos = sample_topic(ulog, "vehicle_local_position")
    gpos = sample_topic(ulog, "vehicle_global_position")
    att = sample_topic(ulog, "vehicle_attitude")
    angvel = sample_topic(ulog, "vehicle_angular_velocity")
    motors = sample_topic(ulog, "actuator_motors")
    hte = sample_topic(ulog, "hover_thrust_estimate")
    bstat = sample_topic(ulog, "battery_status")
    inno_tr = sample_topic(ulog, "estimator_innovation_test_ratios")
    vstat = sample_topic(ulog, "vehicle_status")
    land = sample_topic(ulog, "vehicle_land_detected")
    mres = sample_topic(ulog, "mission_result")

    # Build 10 Hz uniform time grid covering the flight
    t_end = float(t_truth[-1])
    t_grid = np.arange(0.0, t_end + 1e-6, 0.1)

    # EKF2 global position converted to same Lucerne origin tangent frame
    if gpos is not None and len(gpos["timestamp"]) > 0:
        t_gp = gpos["timestamp"].astype(float) * 1e-6
        ekf_n_raw = (gpos["lat"].astype(float) - ORIGIN_LAT_DEG) * math.pi / 180.0 * EARTH_RADIUS_M
        ekf_e_raw = (
            (gpos["lon"].astype(float) - ORIGIN_LON_DEG)
            * math.pi
            / 180.0
            * EARTH_RADIUS_M
            * math.cos(math.radians(ORIGIN_LAT_DEG))
        )
        ekf_agl_raw = gpos["alt"].astype(float) - alt0
    elif lpos is not None and len(lpos["timestamp"]) > 0:
        t_gp = lpos["timestamp"].astype(float) * 1e-6
        ekf_n_raw = lpos["x"].astype(float)
        ekf_e_raw = lpos["y"].astype(float)
        ekf_agl_raw = -lpos["z"].astype(float)
    else:
        t_gp = np.array([])
        ekf_n_raw = ekf_e_raw = ekf_agl_raw = np.array([])

    ekf_n = interp_series(t_grid, t_gp, ekf_n_raw)
    ekf_e = interp_series(t_grid, t_gp, ekf_e_raw)
    ekf_agl = interp_series(t_grid, t_gp, ekf_agl_raw)

    # EKF2 local velocity
    if lpos is not None and len(lpos["timestamp"]) > 0:
        t_lp = lpos["timestamp"].astype(float) * 1e-6
        ekf_vn = interp_series(t_grid, t_lp, lpos["vx"])
        ekf_ve = interp_series(t_grid, t_lp, lpos["vy"])
        ekf_vd = interp_series(t_grid, t_lp, lpos["vz"])
    else:
        ekf_vn = ekf_ve = ekf_vd = np.full_like(t_grid, float("nan"))

    # EKF2 attitude
    if att is not None and len(att["timestamp"]) > 0:
        t_att = att["timestamp"].astype(float) * 1e-6
        er, ep, ey = quat_to_euler(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
        ekf_roll_deg = np.degrees(interp_series(t_grid, t_att, np.unwrap(er)))
        ekf_pitch_deg = np.degrees(interp_series(t_grid, t_att, np.unwrap(ep)))
        ekf_hdg_deg = np.degrees(wrap_pi(interp_series(t_grid, t_att, np.unwrap(ey))))
    else:
        ekf_roll_deg = ekf_pitch_deg = ekf_hdg_deg = np.full_like(t_grid, float("nan"))

    # Angular rates
    if angvel is not None and len(angvel["timestamp"]) > 0:
        t_av = angvel["timestamp"].astype(float) * 1e-6
        p_dps = np.degrees(interp_series(t_grid, t_av, angvel["xyz[0]"]))
        q_dps = np.degrees(interp_series(t_grid, t_av, angvel["xyz[1]"]))
        r_dps = np.degrees(interp_series(t_grid, t_av, angvel["xyz[2]"]))
    else:
        p_dps = q_dps = r_dps = np.full_like(t_grid, float("nan"))

    # Hover thrust estimate
    if hte is not None and len(hte["timestamp"]) > 0:
        t_ht = hte["timestamp"].astype(float) * 1e-6
        ht_est = interp_series(t_grid, t_ht, hte["hover_thrust"])
    else:
        ht_est = np.full_like(t_grid, float("nan"))

    # EKF2 innovation test ratios
    if inno_tr is not None and len(inno_tr["timestamp"]) > 0:
        t_in = inno_tr["timestamp"].astype(float) * 1e-6
        inno_gps_hpos = interp_series(t_grid, t_in, inno_tr["gps_hpos"]) if "gps_hpos" in inno_tr else np.full_like(t_grid, float("nan"))
        inno_baro_vpos = interp_series(t_grid, t_in, inno_tr["baro_vpos"]) if "baro_vpos" in inno_tr else np.full_like(t_grid, float("nan"))
        inno_mag = interp_series(t_grid, t_in, inno_tr["mag_field"]) if "mag_field" in inno_tr else np.full_like(t_grid, float("nan"))
    else:
        inno_gps_hpos = inno_baro_vpos = inno_mag = np.full_like(t_grid, float("nan"))

    # Discrete states
    nav_state = step_hold_series(t_grid, vstat["timestamp"].astype(float) * 1e-6, vstat["nav_state"]) if vstat is not None else np.full_like(t_grid, float("nan"))
    arming_state = step_hold_series(t_grid, vstat["timestamp"].astype(float) * 1e-6, vstat["arming_state"]) if vstat is not None else np.full_like(t_grid, float("nan"))
    landed_flag = step_hold_series(t_grid, land["timestamp"].astype(float) * 1e-6, land["landed"]) if land is not None else np.full_like(t_grid, float("nan"))
    mission_seq = step_hold_series(t_grid, mres["timestamp"].astype(float) * 1e-6, mres["seq_current"]) if mres is not None else np.full_like(t_grid, float("nan"))

    # Interpolate truth onto 10 Hz grid
    tr_n = interp_series(t_grid, t_truth, n_truth)
    tr_e = interp_series(t_grid, t_truth, e_truth)
    tr_agl = interp_series(t_grid, t_truth, agl)
    tr_vn = interp_series(t_grid, t_truth, vn_truth)
    tr_ve = interp_series(t_grid, t_truth, ve_truth)
    tr_vd = interp_series(t_grid, t_truth, vd_truth)
    tr_gs = np.hypot(tr_vn, tr_ve)
    tr_roll = np.degrees(wrap_pi(interp_series(t_grid, t_truth, np.unwrap(df["phi_rad"].to_numpy(dtype=float)))))
    tr_pitch = np.degrees(wrap_pi(interp_series(t_grid, t_truth, np.unwrap(df["theta_rad"].to_numpy(dtype=float)))))
    tr_hdg = np.degrees(wrap_pi(interp_series(t_grid, t_truth, np.unwrap(df["psi_rad"].to_numpy(dtype=float)))))
    tr_tilt = interp_series(t_grid, t_truth, tilt_deg)
    tr_rpm0 = interp_series(t_grid, t_truth, rpm_mat[:, 0])
    tr_rpm1 = interp_series(t_grid, t_truth, rpm_mat[:, 1])
    tr_rpm2 = interp_series(t_grid, t_truth, rpm_mat[:, 2])
    tr_rpm3 = interp_series(t_grid, t_truth, rpm_mat[:, 3])
    tr_cmd_mean = interp_series(t_grid, t_truth, cmd_mean)
    tr_bat_v = interp_series(t_grid, t_truth, bat_v)
    tr_bat_a = interp_series(t_grid, t_truth, bat_a)
    tr_bat_w = interp_series(t_grid, t_truth, bat_w)
    tr_bat_soc = interp_series(t_grid, t_truth, bat_soc)

    # Instantaneous cross-track error from desired track (launch -> target)
    cte_grid = tr_n * PERP_UNIT_N + tr_e * PERP_UNIT_E
    along_grid = tr_n * TRACK_UNIT_N + tr_e * TRACK_UNIT_E

    # Instantaneous EKF2 vs truth errors
    ekf_err_n = ekf_n - tr_n
    ekf_err_e = ekf_e - tr_e
    ekf_err_alt = ekf_agl - tr_agl
    ekf_err_3d = np.sqrt(ekf_err_n**2 + ekf_err_e**2 + ekf_err_alt**2)

    # Active wind vector at each grid timestamp
    gust_active = (cfg.gust_dur_s > 0.0) & (t_grid >= cfg.gust_at_s) & (t_grid <= cfg.gust_at_s + cfg.gust_dur_s)
    wind_n_t = cfg.wind_n_mps + np.where(gust_active, cfg.gust_n_mps, 0.0)
    wind_e_t = cfg.wind_e_mps + np.where(gust_active, cfg.gust_e_mps, 0.0)

    # Write 10 Hz aligned topics_summary.csv
    topics_df = pd.DataFrame(
        {
            "time_s": np.round(t_grid, 3),
            "truth_n_m": np.round(tr_n, 4),
            "truth_e_m": np.round(tr_e, 4),
            "truth_agl_m": np.round(tr_agl, 4),
            "truth_vn_mps": np.round(tr_vn, 4),
            "truth_ve_mps": np.round(tr_ve, 4),
            "truth_vd_mps": np.round(tr_vd, 4),
            "truth_groundspeed_mps": np.round(tr_gs, 4),
            "truth_roll_deg": np.round(tr_roll, 3),
            "truth_pitch_deg": np.round(tr_pitch, 3),
            "truth_heading_deg": np.round(tr_hdg, 3),
            "truth_tilt_deg": np.round(tr_tilt, 3),
            "along_track_m": np.round(along_grid, 4),
            "cross_track_err_m": np.round(cte_grid, 4),
            "ekf_n_m": np.round(ekf_n, 4),
            "ekf_e_m": np.round(ekf_e, 4),
            "ekf_agl_m": np.round(ekf_agl, 4),
            "ekf_vn_mps": np.round(ekf_vn, 4),
            "ekf_ve_mps": np.round(ekf_ve, 4),
            "ekf_vd_mps": np.round(ekf_vd, 4),
            "ekf_roll_deg": np.round(ekf_roll_deg, 3),
            "ekf_pitch_deg": np.round(ekf_pitch_deg, 3),
            "ekf_heading_deg": np.round(ekf_hdg_deg, 3),
            "ekf_pos_err_3d_m": np.round(ekf_err_3d, 4),
            "rate_p_dps": np.round(p_dps, 3),
            "rate_q_dps": np.round(q_dps, 3),
            "rate_r_dps": np.round(r_dps, 3),
            "motor_cmd_mean": np.round(tr_cmd_mean, 4),
            "rpm0": np.round(tr_rpm0, 1),
            "rpm1": np.round(tr_rpm1, 1),
            "rpm2": np.round(tr_rpm2, 1),
            "rpm3": np.round(tr_rpm3, 1),
            "hover_thrust_est": np.round(ht_est, 4),
            "bat_v": np.round(tr_bat_v, 3),
            "bat_a": np.round(tr_bat_a, 3),
            "bat_power_w": np.round(tr_bat_w, 2),
            "bat_soc": np.round(tr_bat_soc, 5),
            "inno_tr_gps_hpos": np.round(inno_gps_hpos, 4),
            "inno_tr_baro_vpos": np.round(inno_baro_vpos, 4),
            "inno_tr_mag": np.round(inno_mag, 4),
            "wind_n_mps": np.round(wind_n_t, 3),
            "wind_e_mps": np.round(wind_e_t, 3),
            "nav_state": nav_state.astype(int),
            "arming_state": arming_state.astype(int),
            "landed": landed_flag.astype(int),
            "mission_seq": mission_seq.astype(int),
        }
    )
    topics_df.to_csv(run_dir / "topics_summary.csv", index=False)

    # Compute flight-phase timing and aggregate metrics from full 250 Hz truth
    airborne = agl > 0.5
    if np.any(airborne):
        air_idx = np.where(airborne)[0]
        takeoff_s = float(t_truth[air_idx[0]])
        touchdown_s = float(t_truth[air_idx[-1]])
        flight_dur_s = touchdown_s - takeoff_s
    else:
        takeoff_s = float("nan")
        touchdown_s = float("nan")
        flight_dur_s = 0.0

    # Landing position = final state (or post-touchdown)
    land_n = float(n_truth[-1])
    land_e = float(e_truth[-1])
    dn_target = land_n - TARGET_N_M
    de_target = land_e - TARGET_E_M
    landing_radial_err = math.hypot(dn_target, de_target)
    landing_along_err = dn_target * TRACK_UNIT_N + de_target * TRACK_UNIT_E
    landing_cross_err = dn_target * PERP_UNIT_N + de_target * PERP_UNIT_E

    # Cross-track error during airborne flight
    cte_full = n_truth * PERP_UNIT_N + e_truth * PERP_UNIT_E
    max_abs_cte = float(np.max(np.abs(cte_full[airborne]))) if np.any(airborne) else float("nan")
    rms_cte = float(np.sqrt(np.mean(cte_full[airborne] ** 2))) if np.any(airborne) else float("nan")

    # Path length flown (horizontal)
    dn_step = np.diff(n_truth)
    de_step = np.diff(e_truth)
    horiz_path_len_m = float(np.sum(np.hypot(dn_step, de_step)))

    # Touchdown vertical speed (just before AGL crosses 0.3 m on descent)
    descent_mask = airborne & (t_truth > (takeoff_s + 5.0)) & (agl < 1.5)
    td_vspeed_mps = float(np.median(vd_truth[descent_mask])) if np.any(descent_mask) else float("nan")

    # Energy integration (Wh) using 250 Hz dt
    dt_arr = np.diff(t_truth, prepend=t_truth[0])
    total_energy_wh = float(np.sum(bat_w * dt_arr) / 3600.0)
    air_energy_wh = float(np.sum(bat_w[airborne] * dt_arr[airborne]) / 3600.0) if np.any(airborne) else 0.0
    mean_air_power_w = float(np.mean(bat_w[airborne])) if np.any(airborne) else 0.0
    peak_power_w = float(np.max(bat_w))
    min_bat_v = float(np.min(bat_v))
    soc_used = float(bat_soc[0] - bat_soc[-1])

    # EKF2 accuracy during flight (t >= 7.0 s when armed & EKF2 converged)
    eval_mask = (t_grid >= 7.0) & np.isfinite(ekf_err_3d)
    ekf_pos_3d_rmse = float(np.sqrt(np.mean(ekf_err_3d[eval_mask] ** 2))) if np.any(eval_mask) else float("nan")
    ekf_horiz_rmse = (
        float(np.sqrt(np.mean(ekf_err_n[eval_mask] ** 2 + ekf_err_e[eval_mask] ** 2)))
        if np.any(eval_mask)
        else float("nan")
    )
    ekf_alt_rmse = float(np.sqrt(np.mean(ekf_err_alt[eval_mask] ** 2))) if np.any(eval_mask) else float("nan")

    roll_diff = np.degrees(wrap_pi(np.radians(ekf_roll_deg - tr_roll)))
    pitch_diff = np.degrees(wrap_pi(np.radians(ekf_pitch_deg - tr_pitch)))
    hdg_diff = np.degrees(wrap_pi(np.radians(ekf_hdg_deg - tr_hdg)))
    ekf_roll_rmse = float(np.sqrt(np.mean(roll_diff[eval_mask] ** 2))) if np.any(eval_mask) else float("nan")
    ekf_pitch_rmse = float(np.sqrt(np.mean(pitch_diff[eval_mask] ** 2))) if np.any(eval_mask) else float("nan")
    ekf_hdg_rmse = float(np.sqrt(np.mean(hdg_diff[eval_mask] ** 2))) if np.any(eval_mask) else float("nan")

    # Wind components projected onto 45 deg NE desired track
    # Positive tailwind pushes along desired track; negative is headwind
    tailwind_mps = cfg.wind_n_mps * TRACK_UNIT_N + cfg.wind_e_mps * TRACK_UNIT_E
    crosswind_mps = cfg.wind_n_mps * PERP_UNIT_N + cfg.wind_e_mps * PERP_UNIT_E

    # Mission completion check
    mission_finished = bool(mres is not None and len(mres["finished"]) > 0 and int(mres["finished"][-1]) == 1)
    final_armed = int(armed[-1])
    success = bool(mission_finished and final_armed == 0 and np.any(airborne) and float(np.max(agl)) > 10.0 and landing_radial_err < 10.0)

    metrics = {
        "run_id": cfg.run_id,
        "run_name": cfg.run_name,
        "seed": cfg.seed,
        "success": int(success),
        "mission_finished": int(mission_finished),
        # Perturbations
        "wind_speed_mps": cfg.wind_speed_mps,
        "wind_to_dir_deg": cfg.wind_to_dir_deg,
        "tailwind_mps": round(tailwind_mps, 4),
        "crosswind_mps": round(crosswind_mps, 4),
        "wind_d_mps": cfg.wind_d_mps,
        "gust_at_s": cfg.gust_at_s,
        "gust_dur_s": cfg.gust_dur_s,
        "gust_speed_mps": cfg.gust_speed_mps,
        "mass_kg": cfg.mass_kg,
        "thrust_scale": cfg.thrust_scale,
        "init_soc": cfg.init_soc,
        "init_heading_deg": cfg.init_heading_deg,
        "gnss_noise_scale": cfg.gnss_noise_scale,
        # Trajectory & landing
        "sim_end_s": round(t_end, 3),
        "takeoff_s": round(takeoff_s, 3),
        "touchdown_s": round(touchdown_s, 3),
        "flight_duration_s": round(flight_dur_s, 3),
        "land_n_m": round(land_n, 4),
        "land_e_m": round(land_e, 4),
        "landing_radial_err_m": round(landing_radial_err, 4),
        "landing_along_track_err_m": round(landing_along_err, 4),
        "landing_cross_track_err_m": round(landing_cross_err, 4),
        "max_abs_cross_track_err_m": round(max_abs_cte, 4),
        "rms_cross_track_err_m": round(rms_cte, 4),
        "horiz_path_length_m": round(horiz_path_len_m, 3),
        "peak_agl_m": round(float(np.max(agl)), 3),
        "max_groundspeed_mps": round(float(np.max(gs_truth)), 3),
        "touchdown_vspeed_mps": round(td_vspeed_mps, 3),
        # Attitude & propulsion
        "max_tilt_deg": round(float(np.max(tilt_deg)), 3),
        "max_roll_deg": round(float(np.max(np.abs(roll_truth_deg))), 3),
        "max_pitch_deg": round(float(np.max(np.abs(pitch_truth_deg))), 3),
        "mean_air_rpm": round(float(np.mean(rpm_mean[airborne])) if np.any(airborne) else 0.0, 1),
        "max_rpm": round(float(np.max(rpm_mat)), 1),
        "mean_air_cmd": round(float(np.mean(cmd_mean[airborne])) if np.any(airborne) else 0.0, 4),
        "mean_hover_thrust_est": round(float(np.nanmean(ht_est[t_grid >= 10.0])), 4),
        # Battery & power
        "mean_air_power_w": round(mean_air_power_w, 2),
        "peak_power_w": round(peak_power_w, 2),
        "air_energy_wh": round(air_energy_wh, 4),
        "total_energy_wh": round(total_energy_wh, 4),
        "min_bat_v": round(min_bat_v, 3),
        "end_bat_soc": round(float(bat_soc[-1]), 5),
        "soc_used": round(soc_used, 5),
        # EKF2 performance vs JSBSim truth
        "ekf_pos_3d_rmse_m": round(ekf_pos_3d_rmse, 4),
        "ekf_horiz_rmse_m": round(ekf_horiz_rmse, 4),
        "ekf_alt_rmse_m": round(ekf_alt_rmse, 4),
        "ekf_roll_rmse_deg": round(ekf_roll_rmse, 4),
        "ekf_pitch_rmse_deg": round(ekf_pitch_rmse, 4),
        "ekf_heading_rmse_deg": round(ekf_hdg_rmse, 4),
        "max_inno_gps_hpos": round(float(np.nanmax(inno_gps_hpos)) if np.any(np.isfinite(inno_gps_hpos)) else float("nan"), 4),
        "max_inno_baro_vpos": round(float(np.nanmax(inno_baro_vpos)) if np.any(np.isfinite(inno_baro_vpos)) else float("nan"), 4),
        "max_inno_mag": round(float(np.nanmax(inno_mag)) if np.any(np.isfinite(inno_mag)) else float("nan"), 4),
    }
    return metrics


def compress_ulog(ulg_path: Path) -> None:
    gz_path = ulg_path.with_suffix(".ulg.gz")
    with ulg_path.open("rb") as f_in, gzip.open(gz_path, "wb", compresslevel=6) as f_out:
        shutil.copyfileobj(f_in, f_out)
    ulg_path.unlink()


def execute_single_run(
    cfg: RunConfig,
    repo_dir: Path,
    runs_dir: Path,
    slot_queue: queue.Queue[int],
    resume: bool,
) -> dict[str, Any]:
    run_dir = runs_dir / cfg.run_name
    metrics_path = run_dir / "metrics.json"
    config_path = run_dir / "config.json"

    if resume and metrics_path.exists() and (run_dir / "topics_summary.csv").exists():
        return json.loads(metrics_path.read_text())

    slot = slot_queue.get()
    t0 = time.monotonic()
    try:
        if run_dir.exists():
            shutil.rmtree(run_dir)
        run_dir.mkdir(parents=True, exist_ok=True)
        config_path.write_text(json.dumps(asdict(cfg), indent=2) + "\n")

        cmd = [
            str(repo_dir / "scripts" / "run_sim.sh"),
            "--instance", str(slot),
            "--scenario", str(repo_dir / "scenarios" / "lucerne_mission_100m.json"),
            "--init", "init_lucerne.xml",
            "--dataman", str(repo_dir / "missions" / "lucerne_100m_land.dataman"),
            "--seed", str(cfg.seed),
            "--output-dir", str(run_dir),
            "--no-fg-udp",
            "--",
            "--mag-ned", LUCERNE_MAG_NED,
            "--wind-ned", f"{cfg.wind_n_mps:.4f},{cfg.wind_e_mps:.4f},{cfg.wind_d_mps:.4f}",
            "--gust-at-s", f"{cfg.gust_at_s:.2f}",
            "--gust-dur-s", f"{cfg.gust_dur_s:.2f}",
            "--gust-ned", f"{cfg.gust_n_mps:.4f},{cfg.gust_e_mps:.4f},{cfg.gust_d_mps:.4f}",
            "--mass-kg", f"{cfg.mass_kg:.4f}",
            "--thrust-scale", f"{cfg.thrust_scale:.4f}",
            "--init-soc", f"{cfg.init_soc:.4f}",
            "--init-yaw-deg", f"{cfg.init_heading_deg:.3f}",
            "--gnss-noise-scale", f"{cfg.gnss_noise_scale:.4f}",
            "--stop-on-disarm",
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
        if res.returncode != 0:
            raise RuntimeError(
                f"{cfg.run_name} failed (rc={res.returncode}): {res.stderr.strip() or res.stdout.strip()}"
            )

        metrics = extract_topics_and_metrics(run_dir, cfg)
        metrics["wall_s"] = round(time.monotonic() - t0, 2)
        metrics_path.write_text(json.dumps(metrics, indent=2) + "\n")

        # Compress raw ULog to keep the 120-run archive compact while preserving 100% of ULog bytes
        ulg_path = run_dir / "flight.ulg"
        if ulg_path.exists():
            compress_ulog(ulg_path)

        return metrics
    finally:
        slot_queue.put(slot)


def compute_summary_stats(df: pd.DataFrame, mc_seed: int) -> dict[str, Any]:
    def col_stats(col: str) -> dict[str, float]:
        s = df[col].dropna().to_numpy(dtype=float)
        return {
            "mean": round(float(np.mean(s)), 4),
            "std": round(float(np.std(s, ddof=1)) if len(s) > 1 else 0.0, 4),
            "min": round(float(np.min(s)), 4),
            "p05": round(float(np.percentile(s, 5)), 4),
            "p50": round(float(np.percentile(s, 50)), 4),
            "p90": round(float(np.percentile(s, 90)), 4),
            "p95": round(float(np.percentile(s, 95)), 4),
            "max": round(float(np.max(s)), 4),
        }

    rad = df["landing_radial_err_m"].dropna().to_numpy(dtype=float)
    stats = {
        "mission": {
            "site": "Lucerne Dry Lake, California, USA",
            "launch_lat_deg": ORIGIN_LAT_DEG,
            "launch_lon_deg": ORIGIN_LON_DEG,
            "elevation_msl_m": ORIGIN_ALT_MSL_M,
            "target_lat_deg": TARGET_LAT_DEG,
            "target_lon_deg": TARGET_LON_DEG,
            "nominal_distance_m": round(NOMINAL_DIST_M, 3),
            "desired_track_bearing_deg": round(math.degrees(math.atan2(TARGET_E_M, TARGET_N_M)), 2),
            "cruise_alt_agl_m": CRUISE_ALT_AGL_M,
            "mag_field_ned_gauss": LUCERNE_MAG_NED,
        },
        "monte_carlo": {
            "mc_seed": mc_seed,
            "total_runs": int(len(df)),
            "successful_runs": int(df["success"].sum()),
            "success_rate_pct": round(100.0 * float(df["success"].mean()), 2),
            "cep50_m": round(float(np.percentile(rad, 50)), 4),
            "cep90_m": round(float(np.percentile(rad, 90)), 4),
            "cep95_m": round(float(np.percentile(rad, 95)), 4),
        },
        "metrics": {
            col: col_stats(col)
            for col in [
                "landing_radial_err_m",
                "landing_along_track_err_m",
                "landing_cross_track_err_m",
                "max_abs_cross_track_err_m",
                "rms_cross_track_err_m",
                "flight_duration_s",
                "peak_agl_m",
                "max_groundspeed_mps",
                "max_tilt_deg",
                "max_rpm",
                "mean_air_power_w",
                "total_energy_wh",
                "min_bat_v",
                "soc_used",
                "ekf_pos_3d_rmse_m",
                "ekf_horiz_rmse_m",
                "ekf_alt_rmse_m",
                "ekf_roll_rmse_deg",
                "ekf_pitch_rmse_deg",
                "ekf_heading_rmse_deg",
            ]
        },
    }
    return stats


def main() -> int:
    parser = argparse.ArgumentParser(description="Run deterministic Lucerne Dry Lake Monte Carlo campaign")
    parser.add_argument("--runs", type=int, default=120, help="Number of Monte Carlo flights (default: 120)")
    parser.add_argument("--mc-seed", type=int, default=2026, help="Master Monte Carlo RNG seed (default: 2026)")
    parser.add_argument("--workers", type=int, default=6, help="Parallel PX4+JSBSim worker instances (default: 6)")
    parser.add_argument("--out-dir", default="out/lucerne_mc_120", help="Output campaign directory")
    parser.add_argument("--resume", action="store_true", help="Skip already-completed runs")
    parser.add_argument("--no-plots", action="store_true", help="Skip automatic plot/README generation")
    args = parser.parse_args()

    repo_dir = Path(__file__).resolve().parent.parent
    out_dir = (repo_dir / args.out_dir).resolve()
    runs_dir = out_dir / "runs"
    mission_dir = out_dir / "mission"
    runs_dir.mkdir(parents=True, exist_ok=True)
    mission_dir.mkdir(parents=True, exist_ok=True)

    # Archive canonical mission plan & dataman inside campaign directory
    shutil.copy2(repo_dir / "missions" / "lucerne_100m_land.plan", mission_dir / "lucerne_100m_land.plan")
    shutil.copy2(repo_dir / "missions" / "lucerne_100m_land.dataman", mission_dir / "lucerne_100m_land.dataman")

    configs = generate_configs(args.runs, args.mc_seed)
    slot_queue: queue.Queue[int] = queue.Queue()
    for s in range(args.workers):
        slot_queue.put(s)

    print(
        f"[MC] Starting {args.runs} deterministic Lucerne Dry Lake 100 m flights "
        f"(workers={args.workers}, mc_seed={args.mc_seed}) -> {out_dir}",
        flush=True,
    )
    t_start = time.monotonic()
    results: list[dict[str, Any]] = []
    failures: list[tuple[str, str]] = []

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
        future_map = {
            pool.submit(execute_single_run, cfg, repo_dir, runs_dir, slot_queue, args.resume): cfg
            for cfg in configs
        }
        completed = 0
        for fut in concurrent.futures.as_completed(future_map):
            cfg = future_map[fut]
            completed += 1
            try:
                m = fut.result()
                results.append(m)
                if completed % 10 == 0 or completed == args.runs or m["success"] == 0:
                    elapsed = time.monotonic() - t_start
                    rate = completed / max(elapsed, 0.1)
                    eta = (args.runs - completed) / max(rate, 1e-6)
                    print(
                        f"[MC] {completed:3d}/{args.runs} | {cfg.run_name}: "
                        f"ok={m['success']} wind={cfg.wind_speed_mps:.1f}m/s "
                        f"err={m['landing_radial_err_m']:.2f}m cte={m['max_abs_cross_track_err_m']:.2f}m "
                        f"tilt={m['max_tilt_deg']:.1f}deg E={m['total_energy_wh']:.2f}Wh "
                        f"| elapsed={elapsed:.1f}s ETA={eta:.1f}s",
                        flush=True,
                    )
            except Exception as exc:
                failures.append((cfg.run_name, str(exc)))
                print(f"[MC] ERROR {cfg.run_name}: {exc}", file=sys.stderr, flush=True)

    results.sort(key=lambda r: r["run_id"])
    df = pd.DataFrame(results)
    df.to_csv(out_dir / "summary.csv", index=False)

    stats = compute_summary_stats(df, args.mc_seed)
    (out_dir / "summary_stats.json").write_text(json.dumps(stats, indent=2) + "\n")

    total_wall = time.monotonic() - t_start
    print(
        f"[MC] Finished {len(results)}/{args.runs} runs in {total_wall:.1f}s "
        f"(success={stats['monte_carlo']['successful_runs']}/{args.runs}, "
        f"CEP50={stats['monte_carlo']['cep50_m']:.3f}m, CEP95={stats['monte_carlo']['cep95_m']:.3f}m)",
        flush=True,
    )
    if failures:
        print(f"[MC] {len(failures)} run(s) failed:", file=sys.stderr)
        for name, msg in failures:
            print(f"  - {name}: {msg}", file=sys.stderr)
        return 1

    if not args.no_plots:
        plot_cmd = [sys.executable, str(repo_dir / "verification" / "plot_lucerne_mc.py"), "--mc-dir", str(out_dir)]
        subprocess.run(plot_cmd, check=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
