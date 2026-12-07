#!/usr/bin/env python3
"""Holybro X500 V2 performance summary from JSBSim state_trace.csv and PX4 flight.ulg."""

import argparse
import csv
import math
from pathlib import Path

import numpy as np


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze Holybro X500 V2 JSBSim performance trace")
    parser.add_argument("--run-dir", required=True, help="Output directory produced by scripts/run_sim.sh")
    args = parser.parse_args()

    run_dir = Path(args.run_dir)
    csv_path = run_dir / "state_trace.csv"
    if not csv_path.exists():
        raise FileNotFoundError(f"Missing {csv_path}")

    rows: dict[str, list[float]] = {}
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for col in reader.fieldnames or []:
            rows[col] = []
        for row in reader:
            for k, v in row.items():
                rows[k].append(float(v))

    data = {k: np.asarray(v, dtype=np.float64) for k, v in rows.items()}
    t_s = data["time_us"] * 1e-6
    agl = data["alt_agl_m"]
    vz = -data["vd_mps"]
    armed = data["armed"] > 0.5
    mean_cmd = 0.25 * (data["cmd0"] + data["cmd1"] + data["cmd2"] + data["cmd3"])
    mean_rpm = 0.25 * (data["rpm0"] + data["rpm1"] + data["rpm2"] + data["rpm3"])
    power_w = data["bat_v"] * data["bat_a"]

    # Identify steady hover samples (AGL > 2 m, |climb_rate| < 0.25 m/s, armed)
    hover_mask = armed & (agl > 2.0) & (np.abs(vz) < 0.25)

    print(f"=== Holybro X500 V2 Performance Summary ({run_dir.name}) ===")
    print(f"Simulated duration : {t_s[-1] - t_s[0]:.2f} s ({len(t_s)} steps)")
    print(f"Peak altitude AGL  : {np.max(agl):.2f} m")
    print(f"Max climb rate     : {np.max(vz):.2f} m/s | Max descent rate: {np.min(vz):.2f} m/s")
    print(f"Final battery SOC  : {data['bat_soc'][-1] * 100.0:.2f}% ({data['bat_v'][-1]:.2f} V)")

    if np.any(hover_mask):
        h_cmd = float(np.mean(mean_cmd[hover_mask]))
        h_rpm = float(np.mean(mean_rpm[hover_mask]))
        h_cur = float(np.mean(data["bat_a"][hover_mask]))
        h_pwr = float(np.mean(power_w[hover_mask]))
        roll_rms_deg = math.degrees(float(np.sqrt(np.mean(data["phi_rad"][hover_mask] ** 2))))
        pitch_rms_deg = math.degrees(float(np.sqrt(np.mean(data["theta_rad"][hover_mask] ** 2))))
        # 80% usable capacity of 4S 5200 mAh pack
        est_endurance_min = (5.2 * 0.80 / max(h_cur, 0.1)) * 60.0
        print(f"\nHover window ({int(np.sum(hover_mask))} samples):")
        print(f"  Mean hover throttle : {h_cmd:.3f}")
        print(f"  Mean rotor speed    : {h_rpm:.0f} RPM")
        print(f"  Mean current / power: {h_cur:.2f} A / {h_pwr:.1f} W")
        print(f"  Est. 80% endurance  : {est_endurance_min:.1f} min")
        print(f"  Roll / Pitch RMS    : {roll_rms_deg:.2f} deg / {pitch_rms_deg:.2f} deg")
    else:
        print("\n(No steady airborne hover window detected in this scenario.)")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
