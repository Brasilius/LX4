# Holybro X500 V2 — Lucerne Dry Lake 100 m Monte Carlo Campaign (120 Deterministic Runs)

## Mission Profile
- **Site:** Lucerne Dry Lake, California, USA
- **Launch Point:** `34.4950000° N, -116.9550000° W` (`868 m MSL`)
- **Land Point:** `34.4956359° N, -116.9542279° W` (`100.03 m` at `45.0°` true bearing NE)
- **Flight Plan:** Takeoff to `+15 m AGL` → Cruise `100 m NE` → Autonomous Land & Auto-Disarm ([lucerne_100m_land.plan](mission/lucerne_100m_land.plan))
- **Determinism:** `PX4_SIM_DETERMINISTIC=1` lockstep (`250 Hz` / `4 ms` tick, `4×` JSBSim substeps = `1 kHz` physics, `seed = 1000 + run_id`, master MC seed `2026`)

## Perturbation Distributions
- **Run 001:** Nominal calm reference (`0 m/s` wind, `2.00 kg`, `1.00×` thrust, `100%` SOC, `0°` heading, `1.00×` GNSS noise)
- **Runs 002–120:**
  - Steady horizontal wind: `Uniform(0.0, 8.0) m/s`, direction `Uniform(0, 360)°`, vertical draft `Normal(0, 0.35) m/s` clipped `[-1.0, 1.0]`
  - Mid-flight convective gust: start `Uniform(16, 28) s`, duration `Uniform(3, 8) s`, amplitude `Uniform(0.0, 3.5) m/s`, random azimuth
  - Airframe mass: `Normal(2.00, 0.05) kg` clipped `[1.85, 2.20] kg`
  - Propulsion thrust scale: `Normal(1.00, 0.025)` clipped `[0.93, 1.07]`
  - Initial battery SOC: `Uniform(70%, 100%)`
  - Initial heading offset: `Uniform(-15°, +15°)`
  - GNSS noise scale: `Uniform(0.70×, 1.50×)`

## Aggregate Results
- **Mission Success Rate:** **120 / 120 (100.0%)**
- **Landing Precision:** **CEP50 = `0.394 m`**, **CEP90 = `0.816 m`**, **CEP95 = `0.929 m`**

| Metric | Mean | Std | p05 | Median (p50) | p95 | Min | Max |
|---|---:|---:|---:|---:|---:|---:|---:|
| Landing radial error [m] | 0.446 | 0.278 | 0.101 | 0.394 | 0.929 | 0.020 | 1.581 |
| Landing along-track error [m] | 0.021 | 0.350 | -0.612 | 0.034 | 0.533 | -0.908 | 1.419 |
| Landing cross-track error [m] | 0.019 | 0.393 | -0.678 | 0.053 | 0.634 | -0.938 | 1.339 |
| Max |cross-track error| [m] | 0.731 | 0.360 | 0.333 | 0.614 | 1.459 | 0.247 | 1.701 |
| Airborne flight duration [s] | 48.282 | 0.865 | 47.036 | 48.204 | 49.588 | 46.468 | 50.792 |
| Peak altitude AGL [m] | 15.588 | 0.527 | 14.681 | 15.648 | 16.307 | 14.416 | 17.337 |
| Max groundspeed [m/s] | 5.168 | 0.099 | 5.004 | 5.184 | 5.304 | 4.916 | 5.347 |
| Peak tilt angle [deg] | 26.287 | 2.706 | 21.121 | 26.439 | 31.165 | 19.128 | 32.506 |
| Peak rotor speed [RPM] | 7141.173 | 544.883 | 6323.650 | 7233.950 | 8033.900 | 6195.100 | 8205.000 |
| Mean airborne power [W] | 258.426 | 10.870 | 242.500 | 258.230 | 276.861 | 231.520 | 295.620 |
| Total mission energy [Wh] | 3.712 | 0.158 | 3.490 | 3.709 | 3.949 | 3.350 | 4.252 |
| Min loaded battery voltage [V] | 15.704 | 0.304 | 15.246 | 15.668 | 16.162 | 15.142 | 16.230 |
| EKF2 3D position RMSE [m] | 0.723 | 0.285 | 0.353 | 0.662 | 1.240 | 0.271 | 1.527 |
| EKF2 horizontal RMSE [m] | 0.391 | 0.169 | 0.160 | 0.355 | 0.702 | 0.132 | 0.875 |
| EKF2 altitude RMSE [m] | 0.583 | 0.289 | 0.235 | 0.507 | 1.163 | 0.161 | 1.430 |
| EKF2 roll RMSE [deg] | 0.109 | 0.042 | 0.053 | 0.103 | 0.180 | 0.040 | 0.270 |
| EKF2 pitch RMSE [deg] | 0.123 | 0.052 | 0.056 | 0.114 | 0.210 | 0.049 | 0.314 |
| EKF2 heading RMSE [deg] | 0.537 | 0.282 | 0.253 | 0.448 | 1.079 | 0.182 | 1.669 |

## Overview Plots
- [01 — All 120 Flight Paths (2D Ground Track)](overview_plots/01_all_flight_paths_2d.png)
- [02 — All Altitude Profiles & Percentile Envelope](overview_plots/02_all_altitude_profiles.png)
- [03 — Landing Dispersion Bullseye & Error Histogram](overview_plots/03_landing_dispersion.png)
- [04 — Wind & Perturbation Sensitivity](overview_plots/04_wind_vs_performance.png)
- [05 — PX4 EKF2 Estimator Accuracy vs JSBSim Truth](overview_plots/05_ekf2_vs_truth_error.png)
- [06 — Propulsion & 4S Battery Performance Envelope](overview_plots/06_power_and_battery.png)

## Notable Runs
- **Nominal calm reference:** [run_001](runs/run_001/flight_path.png) (`err=0.103 m`, `energy=3.77 Wh`)
- **Best landing accuracy:** [run_080](runs/run_080/flight_path.png) (`err=0.020 m`, `wind=4.4 m/s`)
- **Worst landing accuracy:** [run_025](runs/run_025/flight_path.png) (`err=1.581 m`, `wind=2.7 m/s`, `GNSS×1.39`)
- **Strongest steady wind:** [run_057](runs/run_057/flight_path.png) (`wind=7.96 m/s`, `tilt=32.5°`, `err=0.513 m`)
- **Highest peak tilt:** [run_057](runs/run_057/flight_path.png) (`tilt=32.51°`, `wind=7.96 m/s`, `gust=+2.14 m/s`)
- **Largest cross-track excursion:** [run_057](runs/run_057/flight_path.png) (`max CTE=1.70 m`, `crosswind=-5.79 m/s`)
- **Highest mission energy:** [run_114](runs/run_114/flight_path.png) (`4.25 Wh`, `mass=1.95 kg`, `wind=0.21 m/s`)
- **Lowest loaded voltage:** [run_090](runs/run_090/flight_path.png) (`15.14 V`, `SOC0=70.5%`)

## Per-Run Artifacts (`runs/run_XXX/`)
Every run directory contains:
- `flight_path.png` — 4-panel flight path, altitude/climb, attitude/RPMs, and guidance/EKF2/power dashboard
- `topics_summary.csv` — 10 Hz time-aligned table merging JSBSim truth + PX4 ULog topics (`vehicle_local_position`, `vehicle_attitude`, `vehicle_angular_velocity`, `actuator_motors`, `hover_thrust_estimate`, `battery_status`, `estimator_innovation_test_ratios`, `vehicle_status`, `vehicle_land_detected`, `mission_result`)
- `state_trace.csv` — Full 250 Hz JSBSim ground-truth state trace
- `fg_trace.fgfdm` — FlightGear binary replay file (`./build/fg_replay --input runs/run_XXX/fg_trace.fgfdm`)
- `flight.ulg.gz` — Full gzip-compressed PX4 ULog
- `config.json` & `metrics.json` — Exact perturbation values, reproduction CLI, and summary metrics

## Complete Run Index
| Run | Status | Wind [m/s] | Gust [m/s] | Mass [kg] | Thrust | SOC0 [%] | Land Err [m] | Max CTE [m] | Peak Tilt [°] | EKF2 3D RMSE [m] | Energy [Wh] | Plot | Topics |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| run_001 | PASS | 0.00 | 0.00 | 2.00 | 1.000 | 100 | 0.103 | 0.61 | 25.6 | 0.499 | 3.77 | [plot](runs/run_001/flight_path.png) | [csv](runs/run_001/topics_summary.csv) |
| run_002 | PASS | 1.43 | 2.77 | 1.99 | 0.994 | 99 | 1.341 | 1.36 | 27.2 | 0.899 | 3.69 | [plot](runs/run_002/flight_path.png) | [csv](runs/run_002/topics_summary.csv) |
| run_003 | PASS | 6.02 | 0.97 | 2.03 | 0.994 | 70 | 0.295 | 1.00 | 30.8 | 0.692 | 3.57 | [plot](runs/run_003/flight_path.png) | [csv](runs/run_003/topics_summary.csv) |
| run_004 | PASS | 1.56 | 3.06 | 2.04 | 1.028 | 87 | 0.366 | 0.75 | 29.0 | 0.355 | 3.57 | [plot](runs/run_004/flight_path.png) | [csv](runs/run_004/topics_summary.csv) |
| run_005 | PASS | 2.55 | 0.80 | 2.04 | 1.055 | 86 | 0.841 | 0.51 | 28.0 | 0.632 | 3.39 | [plot](runs/run_005/flight_path.png) | [csv](runs/run_005/topics_summary.csv) |
| run_006 | PASS | 3.36 | 1.46 | 2.01 | 1.032 | 85 | 0.895 | 1.18 | 27.9 | 0.854 | 3.63 | [plot](runs/run_006/flight_path.png) | [csv](runs/run_006/topics_summary.csv) |
| run_007 | PASS | 7.92 | 1.98 | 1.94 | 1.004 | 89 | 0.756 | 0.98 | 20.6 | 0.880 | 3.68 | [plot](runs/run_007/flight_path.png) | [csv](runs/run_007/topics_summary.csv) |
| run_008 | PASS | 0.19 | 0.33 | 1.96 | 1.001 | 98 | 0.997 | 0.92 | 27.0 | 0.842 | 4.00 | [plot](runs/run_008/flight_path.png) | [csv](runs/run_008/topics_summary.csv) |
| run_009 | PASS | 6.30 | 0.82 | 2.01 | 1.051 | 82 | 0.111 | 0.35 | 32.3 | 0.489 | 3.47 | [plot](runs/run_009/flight_path.png) | [csv](runs/run_009/topics_summary.csv) |
| run_010 | PASS | 4.85 | 1.18 | 2.03 | 1.012 | 73 | 0.378 | 0.85 | 26.9 | 0.824 | 3.57 | [plot](runs/run_010/flight_path.png) | [csv](runs/run_010/topics_summary.csv) |
| run_011 | PASS | 4.13 | 1.10 | 2.06 | 0.989 | 87 | 0.507 | 0.49 | 28.0 | 0.378 | 3.75 | [plot](runs/run_011/flight_path.png) | [csv](runs/run_011/topics_summary.csv) |
| run_012 | PASS | 5.96 | 2.95 | 1.93 | 0.989 | 73 | 0.952 | 1.13 | 26.4 | 1.239 | 3.63 | [plot](runs/run_012/flight_path.png) | [csv](runs/run_012/topics_summary.csv) |
| run_013 | PASS | 1.73 | 3.20 | 2.08 | 1.014 | 74 | 0.243 | 0.36 | 24.2 | 0.394 | 3.57 | [plot](runs/run_013/flight_path.png) | [csv](runs/run_013/topics_summary.csv) |
| run_014 | PASS | 1.47 | 2.73 | 2.04 | 1.016 | 74 | 0.536 | 0.68 | 26.4 | 0.559 | 3.44 | [plot](runs/run_014/flight_path.png) | [csv](runs/run_014/topics_summary.csv) |
| run_015 | PASS | 2.68 | 2.99 | 1.97 | 1.033 | 92 | 0.402 | 0.42 | 27.4 | 1.171 | 3.56 | [plot](runs/run_015/flight_path.png) | [csv](runs/run_015/topics_summary.csv) |
| run_016 | PASS | 2.20 | 1.13 | 2.06 | 1.019 | 89 | 0.460 | 0.44 | 27.8 | 1.085 | 3.69 | [plot](runs/run_016/flight_path.png) | [csv](runs/run_016/topics_summary.csv) |
| run_017 | PASS | 1.42 | 0.72 | 2.01 | 0.963 | 76 | 1.003 | 0.90 | 26.3 | 1.073 | 3.80 | [plot](runs/run_017/flight_path.png) | [csv](runs/run_017/topics_summary.csv) |
| run_018 | PASS | 1.64 | 0.99 | 2.05 | 0.987 | 83 | 0.308 | 0.61 | 26.4 | 1.345 | 3.81 | [plot](runs/run_018/flight_path.png) | [csv](runs/run_018/topics_summary.csv) |
| run_019 | PASS | 4.26 | 1.94 | 1.97 | 0.985 | 87 | 0.452 | 0.67 | 26.7 | 0.933 | 3.81 | [plot](runs/run_019/flight_path.png) | [csv](runs/run_019/topics_summary.csv) |
| run_020 | PASS | 2.36 | 3.31 | 1.99 | 0.995 | 85 | 0.542 | 0.50 | 26.7 | 0.400 | 3.74 | [plot](runs/run_020/flight_path.png) | [csv](runs/run_020/topics_summary.csv) |
| run_021 | PASS | 1.88 | 2.18 | 2.03 | 0.972 | 87 | 0.567 | 0.60 | 27.0 | 0.524 | 3.88 | [plot](runs/run_021/flight_path.png) | [csv](runs/run_021/topics_summary.csv) |
| run_022 | PASS | 3.52 | 0.06 | 1.94 | 1.021 | 100 | 0.513 | 0.61 | 28.5 | 1.095 | 3.76 | [plot](runs/run_022/flight_path.png) | [csv](runs/run_022/topics_summary.csv) |
| run_023 | PASS | 4.73 | 2.65 | 1.94 | 1.004 | 96 | 0.252 | 1.07 | 23.2 | 1.527 | 3.86 | [plot](runs/run_023/flight_path.png) | [csv](runs/run_023/topics_summary.csv) |
| run_024 | PASS | 4.18 | 1.51 | 2.07 | 1.001 | 85 | 0.913 | 0.69 | 30.0 | 1.166 | 3.75 | [plot](runs/run_024/flight_path.png) | [csv](runs/run_024/topics_summary.csv) |
| run_025 | PASS | 2.69 | 1.37 | 1.97 | 1.022 | 85 | 1.581 | 0.68 | 24.1 | 0.932 | 3.53 | [plot](runs/run_025/flight_path.png) | [csv](runs/run_025/topics_summary.csv) |
| run_026 | PASS | 1.55 | 2.89 | 1.99 | 0.956 | 79 | 0.150 | 0.42 | 26.1 | 0.549 | 3.88 | [plot](runs/run_026/flight_path.png) | [csv](runs/run_026/topics_summary.csv) |
| run_027 | PASS | 6.53 | 2.49 | 1.97 | 0.981 | 98 | 0.283 | 1.39 | 23.3 | 1.031 | 3.97 | [plot](runs/run_027/flight_path.png) | [csv](runs/run_027/topics_summary.csv) |
| run_028 | PASS | 1.18 | 0.70 | 2.02 | 0.972 | 72 | 0.098 | 0.28 | 26.1 | 0.409 | 3.63 | [plot](runs/run_028/flight_path.png) | [csv](runs/run_028/topics_summary.csv) |
| run_029 | PASS | 5.28 | 2.30 | 1.99 | 1.021 | 81 | 0.203 | 0.82 | 22.4 | 0.396 | 3.54 | [plot](runs/run_029/flight_path.png) | [csv](runs/run_029/topics_summary.csv) |
| run_030 | PASS | 7.95 | 1.70 | 2.01 | 0.976 | 77 | 0.294 | 1.30 | 20.9 | 0.617 | 3.83 | [plot](runs/run_030/flight_path.png) | [csv](runs/run_030/topics_summary.csv) |
| run_031 | PASS | 4.20 | 0.87 | 1.98 | 0.996 | 81 | 0.640 | 0.61 | 28.6 | 0.747 | 3.66 | [plot](runs/run_031/flight_path.png) | [csv](runs/run_031/topics_summary.csv) |
| run_032 | PASS | 5.11 | 2.12 | 2.00 | 1.007 | 72 | 0.304 | 0.40 | 30.7 | 0.504 | 3.63 | [plot](runs/run_032/flight_path.png) | [csv](runs/run_032/topics_summary.csv) |
| run_033 | PASS | 5.76 | 3.17 | 1.98 | 1.005 | 87 | 0.056 | 0.49 | 24.3 | 0.545 | 3.76 | [plot](runs/run_033/flight_path.png) | [csv](runs/run_033/topics_summary.csv) |
| run_034 | PASS | 0.05 | 0.81 | 1.97 | 0.998 | 88 | 0.319 | 0.66 | 26.1 | 0.591 | 3.72 | [plot](runs/run_034/flight_path.png) | [csv](runs/run_034/topics_summary.csv) |
| run_035 | PASS | 7.46 | 1.44 | 2.07 | 1.024 | 85 | 0.723 | 0.27 | 21.1 | 0.586 | 3.57 | [plot](runs/run_035/flight_path.png) | [csv](runs/run_035/topics_summary.csv) |
| run_036 | PASS | 6.04 | 0.31 | 2.06 | 0.998 | 97 | 0.107 | 0.67 | 23.0 | 0.271 | 3.81 | [plot](runs/run_036/flight_path.png) | [csv](runs/run_036/topics_summary.csv) |
| run_037 | PASS | 0.76 | 0.81 | 1.95 | 1.001 | 82 | 0.273 | 0.53 | 25.6 | 0.489 | 3.77 | [plot](runs/run_037/flight_path.png) | [csv](runs/run_037/topics_summary.csv) |
| run_038 | PASS | 1.56 | 3.10 | 2.10 | 1.010 | 75 | 0.349 | 0.47 | 25.7 | 0.475 | 3.52 | [plot](runs/run_038/flight_path.png) | [csv](runs/run_038/topics_summary.csv) |
| run_039 | PASS | 7.65 | 2.09 | 2.05 | 1.031 | 94 | 0.147 | 1.36 | 20.2 | 0.539 | 3.62 | [plot](runs/run_039/flight_path.png) | [csv](runs/run_039/topics_summary.csv) |
| run_040 | PASS | 0.86 | 1.07 | 1.99 | 1.037 | 83 | 0.091 | 0.47 | 25.1 | 0.574 | 3.50 | [plot](runs/run_040/flight_path.png) | [csv](runs/run_040/topics_summary.csv) |
| run_041 | PASS | 3.95 | 1.74 | 2.07 | 1.052 | 97 | 0.722 | 0.75 | 25.5 | 0.740 | 3.55 | [plot](runs/run_041/flight_path.png) | [csv](runs/run_041/topics_summary.csv) |
| run_042 | PASS | 2.82 | 3.27 | 2.03 | 1.001 | 75 | 0.408 | 0.44 | 28.2 | 0.392 | 3.57 | [plot](runs/run_042/flight_path.png) | [csv](runs/run_042/topics_summary.csv) |
| run_043 | PASS | 5.80 | 0.32 | 2.04 | 0.966 | 85 | 0.291 | 0.57 | 30.8 | 0.911 | 3.95 | [plot](runs/run_043/flight_path.png) | [csv](runs/run_043/topics_summary.csv) |
| run_044 | PASS | 0.82 | 2.09 | 2.00 | 1.006 | 81 | 0.666 | 0.45 | 25.2 | 0.894 | 3.61 | [plot](runs/run_044/flight_path.png) | [csv](runs/run_044/topics_summary.csv) |
| run_045 | PASS | 3.36 | 2.51 | 1.91 | 0.993 | 77 | 0.596 | 0.47 | 26.8 | 0.520 | 3.78 | [plot](runs/run_045/flight_path.png) | [csv](runs/run_045/topics_summary.csv) |
| run_046 | PASS | 1.35 | 2.16 | 2.00 | 1.064 | 78 | 0.255 | 0.50 | 27.0 | 1.110 | 3.35 | [plot](runs/run_046/flight_path.png) | [csv](runs/run_046/topics_summary.csv) |
| run_047 | PASS | 4.74 | 2.71 | 1.94 | 0.993 | 93 | 0.127 | 0.55 | 23.5 | 1.311 | 3.81 | [plot](runs/run_047/flight_path.png) | [csv](runs/run_047/topics_summary.csv) |
| run_048 | PASS | 6.49 | 2.22 | 2.05 | 0.982 | 96 | 0.246 | 1.01 | 31.3 | 0.717 | 3.76 | [plot](runs/run_048/flight_path.png) | [csv](runs/run_048/topics_summary.csv) |
| run_049 | PASS | 6.37 | 2.90 | 2.07 | 1.023 | 93 | 0.769 | 1.48 | 24.0 | 1.204 | 3.71 | [plot](runs/run_049/flight_path.png) | [csv](runs/run_049/topics_summary.csv) |
| run_050 | PASS | 2.19 | 3.23 | 1.96 | 1.059 | 94 | 0.355 | 0.34 | 28.5 | 0.500 | 3.51 | [plot](runs/run_050/flight_path.png) | [csv](runs/run_050/topics_summary.csv) |
| run_051 | PASS | 0.51 | 2.76 | 1.97 | 1.000 | 84 | 0.101 | 0.39 | 25.8 | 0.298 | 3.69 | [plot](runs/run_051/flight_path.png) | [csv](runs/run_051/topics_summary.csv) |
| run_052 | PASS | 7.37 | 2.39 | 2.04 | 0.995 | 78 | 0.415 | 1.41 | 26.0 | 1.492 | 3.63 | [plot](runs/run_052/flight_path.png) | [csv](runs/run_052/topics_summary.csv) |
| run_053 | PASS | 2.23 | 1.38 | 1.96 | 0.998 | 85 | 0.264 | 0.33 | 24.6 | 0.749 | 3.79 | [plot](runs/run_053/flight_path.png) | [csv](runs/run_053/topics_summary.csv) |
| run_054 | PASS | 4.33 | 3.22 | 2.01 | 1.028 | 92 | 0.862 | 0.88 | 27.2 | 0.932 | 3.57 | [plot](runs/run_054/flight_path.png) | [csv](runs/run_054/topics_summary.csv) |
| run_055 | PASS | 4.29 | 3.32 | 2.00 | 0.993 | 87 | 0.359 | 0.53 | 27.3 | 0.813 | 3.75 | [plot](runs/run_055/flight_path.png) | [csv](runs/run_055/topics_summary.csv) |
| run_056 | PASS | 0.62 | 1.77 | 2.06 | 0.979 | 96 | 0.827 | 0.76 | 25.3 | 1.130 | 3.95 | [plot](runs/run_056/flight_path.png) | [csv](runs/run_056/topics_summary.csv) |
| run_057 | PASS | 7.96 | 2.14 | 2.02 | 0.948 | 74 | 0.513 | 1.70 | 32.5 | 0.748 | 3.91 | [plot](runs/run_057/flight_path.png) | [csv](runs/run_057/topics_summary.csv) |
| run_058 | PASS | 5.40 | 2.53 | 1.98 | 0.981 | 74 | 0.690 | 1.00 | 22.5 | 0.913 | 3.68 | [plot](runs/run_058/flight_path.png) | [csv](runs/run_058/topics_summary.csv) |
| run_059 | PASS | 5.56 | 0.30 | 2.00 | 0.999 | 97 | 0.516 | 0.68 | 23.3 | 1.024 | 3.87 | [plot](runs/run_059/flight_path.png) | [csv](runs/run_059/topics_summary.csv) |
| run_060 | PASS | 5.06 | 0.18 | 2.07 | 0.974 | 85 | 0.518 | 0.65 | 25.2 | 0.775 | 3.86 | [plot](runs/run_060/flight_path.png) | [csv](runs/run_060/topics_summary.csv) |
| run_061 | PASS | 5.91 | 2.48 | 2.02 | 0.984 | 95 | 0.404 | 0.58 | 31.2 | 0.608 | 3.94 | [plot](runs/run_061/flight_path.png) | [csv](runs/run_061/topics_summary.csv) |
| run_062 | PASS | 4.06 | 3.50 | 1.95 | 1.046 | 79 | 0.124 | 0.40 | 24.4 | 0.546 | 3.54 | [plot](runs/run_062/flight_path.png) | [csv](runs/run_062/topics_summary.csv) |
| run_063 | PASS | 6.28 | 2.96 | 2.04 | 0.966 | 100 | 0.159 | 1.06 | 25.9 | 0.365 | 3.93 | [plot](runs/run_063/flight_path.png) | [csv](runs/run_063/topics_summary.csv) |
| run_064 | PASS | 1.14 | 0.83 | 1.99 | 0.966 | 88 | 0.047 | 0.36 | 28.1 | 0.403 | 3.81 | [plot](runs/run_064/flight_path.png) | [csv](runs/run_064/topics_summary.csv) |
| run_065 | PASS | 7.09 | 0.72 | 2.05 | 1.001 | 89 | 0.390 | 1.46 | 22.9 | 0.779 | 3.74 | [plot](runs/run_065/flight_path.png) | [csv](runs/run_065/topics_summary.csv) |
| run_066 | PASS | 3.68 | 1.69 | 1.96 | 0.963 | 99 | 0.307 | 0.36 | 24.7 | 0.577 | 3.98 | [plot](runs/run_066/flight_path.png) | [csv](runs/run_066/topics_summary.csv) |
| run_067 | PASS | 2.98 | 1.34 | 1.95 | 0.974 | 92 | 0.740 | 0.60 | 28.5 | 1.172 | 3.90 | [plot](runs/run_067/flight_path.png) | [csv](runs/run_067/topics_summary.csv) |
| run_068 | PASS | 1.19 | 2.12 | 2.01 | 0.995 | 93 | 0.575 | 0.36 | 26.4 | 0.476 | 3.66 | [plot](runs/run_068/flight_path.png) | [csv](runs/run_068/topics_summary.csv) |
| run_069 | PASS | 3.66 | 0.80 | 2.09 | 0.987 | 84 | 0.263 | 0.73 | 28.0 | 0.610 | 3.80 | [plot](runs/run_069/flight_path.png) | [csv](runs/run_069/topics_summary.csv) |
| run_070 | PASS | 6.86 | 2.28 | 2.05 | 1.009 | 81 | 0.275 | 1.61 | 31.2 | 0.628 | 3.73 | [plot](runs/run_070/flight_path.png) | [csv](runs/run_070/topics_summary.csv) |
| run_071 | PASS | 0.66 | 0.85 | 2.03 | 0.982 | 75 | 0.420 | 0.62 | 26.1 | 0.695 | 3.74 | [plot](runs/run_071/flight_path.png) | [csv](runs/run_071/topics_summary.csv) |
| run_072 | PASS | 6.29 | 2.08 | 1.97 | 1.014 | 83 | 0.648 | 1.26 | 27.4 | 1.100 | 3.60 | [plot](runs/run_072/flight_path.png) | [csv](runs/run_072/topics_summary.csv) |
| run_073 | PASS | 1.89 | 2.57 | 2.01 | 0.953 | 91 | 0.154 | 0.35 | 26.1 | 0.353 | 4.07 | [plot](runs/run_073/flight_path.png) | [csv](runs/run_073/topics_summary.csv) |
| run_074 | PASS | 1.71 | 1.61 | 2.04 | 0.992 | 73 | 0.815 | 0.67 | 26.2 | 0.575 | 3.55 | [plot](runs/run_074/flight_path.png) | [csv](runs/run_074/topics_summary.csv) |
| run_075 | PASS | 1.88 | 0.17 | 2.01 | 0.993 | 97 | 0.480 | 0.35 | 24.8 | 0.464 | 3.90 | [plot](runs/run_075/flight_path.png) | [csv](runs/run_075/topics_summary.csv) |
| run_076 | PASS | 6.32 | 3.40 | 2.01 | 0.990 | 89 | 0.397 | 1.18 | 26.6 | 0.646 | 3.75 | [plot](runs/run_076/flight_path.png) | [csv](runs/run_076/topics_summary.csv) |
| run_077 | PASS | 2.06 | 2.24 | 1.97 | 1.020 | 74 | 0.437 | 0.39 | 26.9 | 0.537 | 3.47 | [plot](runs/run_077/flight_path.png) | [csv](runs/run_077/topics_summary.csv) |
| run_078 | PASS | 1.85 | 2.46 | 2.03 | 0.964 | 75 | 0.259 | 0.25 | 25.2 | 0.330 | 3.86 | [plot](runs/run_078/flight_path.png) | [csv](runs/run_078/topics_summary.csv) |
| run_079 | PASS | 5.76 | 1.87 | 1.92 | 0.991 | 82 | 0.647 | 1.20 | 24.7 | 0.767 | 3.68 | [plot](runs/run_079/flight_path.png) | [csv](runs/run_079/topics_summary.csv) |
| run_080 | PASS | 4.37 | 3.46 | 2.02 | 1.012 | 90 | 0.020 | 0.45 | 24.1 | 0.298 | 3.65 | [plot](runs/run_080/flight_path.png) | [csv](runs/run_080/topics_summary.csv) |
| run_081 | PASS | 1.03 | 2.00 | 2.00 | 1.032 | 87 | 0.294 | 1.12 | 25.7 | 1.036 | 3.53 | [plot](runs/run_081/flight_path.png) | [csv](runs/run_081/topics_summary.csv) |
| run_082 | PASS | 7.16 | 1.12 | 1.94 | 0.991 | 83 | 0.761 | 0.84 | 19.1 | 0.734 | 3.70 | [plot](runs/run_082/flight_path.png) | [csv](runs/run_082/topics_summary.csv) |
| run_083 | PASS | 5.59 | 0.25 | 2.01 | 0.979 | 76 | 0.548 | 0.90 | 28.8 | 0.484 | 3.71 | [plot](runs/run_083/flight_path.png) | [csv](runs/run_083/topics_summary.csv) |
| run_084 | PASS | 0.85 | 3.41 | 1.97 | 0.984 | 88 | 0.599 | 0.48 | 25.7 | 0.517 | 3.78 | [plot](runs/run_084/flight_path.png) | [csv](runs/run_084/topics_summary.csv) |
| run_085 | PASS | 1.31 | 1.02 | 1.94 | 1.036 | 95 | 0.552 | 0.32 | 27.3 | 0.742 | 3.59 | [plot](runs/run_085/flight_path.png) | [csv](runs/run_085/topics_summary.csv) |
| run_086 | PASS | 6.13 | 1.26 | 1.98 | 0.999 | 96 | 0.511 | 1.33 | 24.6 | 0.715 | 3.91 | [plot](runs/run_086/flight_path.png) | [csv](runs/run_086/topics_summary.csv) |
| run_087 | PASS | 5.82 | 2.43 | 1.99 | 0.979 | 77 | 0.590 | 1.13 | 26.4 | 0.845 | 3.67 | [plot](runs/run_087/flight_path.png) | [csv](runs/run_087/topics_summary.csv) |
| run_088 | PASS | 7.39 | 1.96 | 2.01 | 1.036 | 91 | 0.569 | 0.60 | 31.8 | 0.930 | 3.71 | [plot](runs/run_088/flight_path.png) | [csv](runs/run_088/topics_summary.csv) |
| run_089 | PASS | 2.14 | 2.45 | 2.04 | 0.980 | 84 | 0.264 | 0.34 | 27.0 | 0.887 | 3.80 | [plot](runs/run_089/flight_path.png) | [csv](runs/run_089/topics_summary.csv) |
| run_090 | PASS | 7.85 | 0.09 | 2.04 | 0.987 | 70 | 0.451 | 0.97 | 32.4 | 0.987 | 3.75 | [plot](runs/run_090/flight_path.png) | [csv](runs/run_090/topics_summary.csv) |
| run_091 | PASS | 2.62 | 2.22 | 2.03 | 1.023 | 94 | 0.151 | 0.43 | 27.2 | 0.345 | 3.60 | [plot](runs/run_091/flight_path.png) | [csv](runs/run_091/topics_summary.csv) |
| run_092 | PASS | 2.34 | 2.13 | 2.00 | 0.996 | 75 | 0.145 | 0.32 | 24.3 | 0.400 | 3.67 | [plot](runs/run_092/flight_path.png) | [csv](runs/run_092/topics_summary.csv) |
| run_093 | PASS | 5.63 | 1.05 | 1.98 | 0.987 | 99 | 0.327 | 0.48 | 21.5 | 0.783 | 3.94 | [plot](runs/run_093/flight_path.png) | [csv](runs/run_093/topics_summary.csv) |
| run_094 | PASS | 5.47 | 3.34 | 2.04 | 1.006 | 78 | 0.340 | 0.91 | 22.1 | 0.420 | 3.54 | [plot](runs/run_094/flight_path.png) | [csv](runs/run_094/topics_summary.csv) |
| run_095 | PASS | 7.08 | 1.13 | 1.98 | 0.999 | 93 | 0.229 | 1.52 | 22.5 | 0.786 | 3.79 | [plot](runs/run_095/flight_path.png) | [csv](runs/run_095/topics_summary.csv) |
| run_096 | PASS | 7.56 | 1.80 | 2.13 | 1.008 | 94 | 0.144 | 0.61 | 19.5 | 0.540 | 3.73 | [plot](runs/run_096/flight_path.png) | [csv](runs/run_096/topics_summary.csv) |
| run_097 | PASS | 7.32 | 2.61 | 1.92 | 0.993 | 74 | 0.703 | 1.23 | 27.8 | 0.931 | 3.55 | [plot](runs/run_097/flight_path.png) | [csv](runs/run_097/topics_summary.csv) |
| run_098 | PASS | 2.86 | 0.96 | 2.07 | 1.026 | 82 | 0.130 | 0.26 | 27.7 | 0.558 | 3.52 | [plot](runs/run_098/flight_path.png) | [csv](runs/run_098/topics_summary.csv) |
| run_099 | PASS | 4.98 | 2.49 | 1.97 | 1.005 | 98 | 0.273 | 0.52 | 21.1 | 1.278 | 3.85 | [plot](runs/run_099/flight_path.png) | [csv](runs/run_099/topics_summary.csv) |
| run_100 | PASS | 3.04 | 2.47 | 2.01 | 0.988 | 76 | 0.757 | 0.66 | 26.8 | 0.533 | 3.79 | [plot](runs/run_100/flight_path.png) | [csv](runs/run_100/topics_summary.csv) |
| run_101 | PASS | 1.82 | 3.31 | 1.97 | 1.028 | 81 | 0.928 | 0.86 | 27.9 | 0.823 | 3.58 | [plot](runs/run_101/flight_path.png) | [csv](runs/run_101/topics_summary.csv) |
| run_102 | PASS | 2.50 | 2.32 | 2.00 | 0.967 | 98 | 0.723 | 0.88 | 27.6 | 0.727 | 3.93 | [plot](runs/run_102/flight_path.png) | [csv](runs/run_102/topics_summary.csv) |
| run_103 | PASS | 1.47 | 3.37 | 2.01 | 0.974 | 98 | 0.408 | 0.56 | 29.4 | 0.834 | 3.93 | [plot](runs/run_103/flight_path.png) | [csv](runs/run_103/topics_summary.csv) |
| run_104 | PASS | 4.79 | 0.94 | 2.04 | 0.983 | 86 | 0.230 | 0.53 | 28.4 | 0.489 | 3.67 | [plot](runs/run_104/flight_path.png) | [csv](runs/run_104/topics_summary.csv) |
| run_105 | PASS | 1.89 | 0.81 | 2.09 | 0.998 | 93 | 0.278 | 0.42 | 25.5 | 1.208 | 3.84 | [plot](runs/run_105/flight_path.png) | [csv](runs/run_105/topics_summary.csv) |
| run_106 | PASS | 4.65 | 0.63 | 1.96 | 1.033 | 93 | 0.932 | 0.98 | 23.7 | 0.765 | 3.55 | [plot](runs/run_106/flight_path.png) | [csv](runs/run_106/topics_summary.csv) |
| run_107 | PASS | 2.73 | 0.08 | 2.02 | 0.975 | 84 | 0.375 | 0.49 | 27.1 | 0.679 | 3.84 | [plot](runs/run_107/flight_path.png) | [csv](runs/run_107/topics_summary.csv) |
| run_108 | PASS | 5.45 | 0.15 | 2.02 | 0.956 | 91 | 0.526 | 0.69 | 26.7 | 1.264 | 3.88 | [plot](runs/run_108/flight_path.png) | [csv](runs/run_108/topics_summary.csv) |
| run_109 | PASS | 5.38 | 0.21 | 1.96 | 0.983 | 77 | 0.246 | 1.07 | 27.7 | 0.283 | 3.61 | [plot](runs/run_109/flight_path.png) | [csv](runs/run_109/topics_summary.csv) |
| run_110 | PASS | 3.70 | 3.02 | 1.96 | 0.989 | 96 | 0.131 | 0.55 | 28.3 | 0.601 | 3.82 | [plot](runs/run_110/flight_path.png) | [csv](runs/run_110/topics_summary.csv) |
| run_111 | PASS | 5.37 | 3.08 | 2.01 | 1.057 | 72 | 0.511 | 1.06 | 23.8 | 1.063 | 3.39 | [plot](runs/run_111/flight_path.png) | [csv](runs/run_111/topics_summary.csv) |
| run_112 | PASS | 0.35 | 2.24 | 2.04 | 1.017 | 83 | 0.173 | 0.70 | 26.4 | 0.357 | 3.62 | [plot](runs/run_112/flight_path.png) | [csv](runs/run_112/topics_summary.csv) |
| run_113 | PASS | 1.54 | 1.52 | 2.05 | 1.029 | 82 | 0.059 | 0.41 | 25.8 | 0.643 | 3.49 | [plot](runs/run_113/flight_path.png) | [csv](runs/run_113/topics_summary.csv) |
| run_114 | PASS | 0.21 | 1.37 | 1.95 | 0.930 | 99 | 0.625 | 0.89 | 25.5 | 0.943 | 4.25 | [plot](runs/run_114/flight_path.png) | [csv](runs/run_114/topics_summary.csv) |
| run_115 | PASS | 0.53 | 1.50 | 1.95 | 1.026 | 84 | 0.390 | 0.43 | 26.9 | 0.412 | 3.52 | [plot](runs/run_115/flight_path.png) | [csv](runs/run_115/topics_summary.csv) |
| run_116 | PASS | 6.77 | 1.35 | 1.92 | 0.981 | 84 | 0.194 | 1.68 | 28.3 | 0.556 | 3.87 | [plot](runs/run_116/flight_path.png) | [csv](runs/run_116/topics_summary.csv) |
| run_117 | PASS | 0.53 | 0.28 | 1.90 | 1.043 | 77 | 0.275 | 0.34 | 26.5 | 0.599 | 3.63 | [plot](runs/run_117/flight_path.png) | [csv](runs/run_117/topics_summary.csv) |
| run_118 | PASS | 0.55 | 2.38 | 2.06 | 0.992 | 96 | 0.391 | 0.68 | 27.9 | 0.622 | 3.83 | [plot](runs/run_118/flight_path.png) | [csv](runs/run_118/topics_summary.csv) |
| run_119 | PASS | 7.06 | 0.73 | 1.98 | 1.022 | 82 | 0.638 | 1.51 | 30.9 | 0.599 | 3.54 | [plot](runs/run_119/flight_path.png) | [csv](runs/run_119/topics_summary.csv) |
| run_120 | PASS | 1.80 | 0.80 | 1.99 | 1.007 | 84 | 0.697 | 0.44 | 26.8 | 0.604 | 3.59 | [plot](runs/run_120/flight_path.png) | [csv](runs/run_120/topics_summary.csv) |
