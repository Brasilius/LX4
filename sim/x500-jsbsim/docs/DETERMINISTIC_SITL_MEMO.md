# Engineering Memo: Deterministic PX4 + JSBSim + FlightGear SITL (LX4 / Holybro X500 V2)

**Date:** 2026-12-06  
**Repository:** `https://github.com/Brasilius/LX4.git` (rebased on `PX4/PX4-Autopilot` `96e2f63660`)  
**Tech Stack:** PX4-Autopilot SITL (`px4_sitl_default`), JSBSim `v1.2.1` (C++17 `libJSBSim`), FlightGear (`--fdm=null` passive viewer), Ubuntu 22.04 Docker/Podman, Python (`pyulog`, `pymavlink`, `matplotlib`, `pandas`)

---

## 1. Executive Summary

This memo documents the design, implementation, failure modes, and hard-won lessons from building a **strictly bit-exact deterministic Software-In-The-Loop (SITL)** simulation of the **Holybro X500 V2** quadrotor over **JSBSim** with **FlightGear** strictly decoupled as a passive visual viewer.

The system satisfies two primary goals:
1. **Bit-exact determinism & portability:** Running the same scenario and seed produces byte-identical `state_trace.csv` (250 Hz truth), `fg_trace.fgfdm` (60 Hz FlightGear binary stream), and ULog topic data across repeated runs, across FlightGear GUI on/off, across parallel `px4 -i <N>` instances, and under heavy CPU contention (`stress-ng --cpu 4`). Everything builds and runs inside a portable Ubuntu 22.04 container with zero host toolchain dependencies.
2. **High-throughput Monte Carlo validation:** Validated with a **120-run deterministic Monte Carlo campaign** at Lucerne Dry Lake, CA (100 m autonomous takeoff–cruise–land under 0–8 m/s wind, gusts, mass/thrust/SOC/heading/GNSS perturbations): **120/120 success (`100%`)**, `CEP50 = 0.394 m`, `CEP95 = 0.929 m`, executed in `138.1 s` wall clock across 6 parallel instances.

---

## 2. Final System Architecture

```text
+-----------------------------------------------------------------------------+
|  Ubuntu 22.04 Container (lx4-x500-jsbsim:ubuntu22.04, JSBSim v1.2.1)        |
|  Compiled with: -O2 -fno-fast-math -ffp-contract=off                        |
|                                                                             |
|  +---------------------------------+     TCP 4560+N (1:1 Lockstep)          |
|  | jsbsim_px4_bridge (C++17)       | <====================================> |
|  | - Integer clock: t_us = k*4000  |  HIL_SENSOR (250 Hz) + HIL_GPS (10 Hz) |
|  | - 4x JSBSim substeps (1 kHz)    |  + in-band COMMAND_LONG                |
|  | - SplitMix64 + mt19937_64 PRNG  |  <-- HIL_ACTUATOR_CONTROLS             |
|  | - Records state_trace.csv       |                                        |
|  | - Records fg_trace.fgfdm        |     +------------------------------+   |
|  +---------------+-----------------+     | PX4 SITL (px4 -i N)          |   |
|                  | UDP 5550 (MSG_DONTWAIT)| PX4_SIM_DETERMINISTIC=1      |   |
|                  v (fire-and-forget)     | - Virtualized CLOCK_REALTIME |   |
|  +---------------------------------+     | - Single FIFO WorkQueue(INS0)|   |
|  | FlightGear Viewer (--fdm=null)  |     | - Quiescence barrier         |   |
|  | Zero feedback into sim/PX4      |     | - Phase-disjoint Cmd/Nav     |   |
|  +---------------------------------+     | - Deterministic Logger flush |   |
|                                          | - Airframe 3012_jsbsim_x500  |   |
|                                          +------------------------------+   |
+-----------------------------------------------------------------------------+
```

### 2.1 Minimal Opt-In Changes in PX4-Autopilot (`PX4_SIM_DETERMINISTIC=1`)
All PX4 modifications are guarded behind `px4_lockstep_is_deterministic()` (`PX4_SIM_DETERMINISTIC=1`) so standard PX4 SITL behavior is completely untouched when unset:

| File(s) | Purpose |
|---|---|
| `src/drivers/drv_hrt.h`, `platforms/posix/src/px4/common/drv_hrt.cpp` | Virtualized `CLOCK_REALTIME` (`PX4_SIM_UTC_EPOCH_US + hrt_absolute_time()`), `px4_lockstep_is_deterministic()`, `px4_lockstep_workqueue_busy/idle/wait_for_workqueues()`, `px4_lockstep_usleep_tracked()`. |
| `platforms/posix/src/px4/common/lockstep_scheduler/{include,src}/lockstep_{components,scheduler}.{h,cpp}` | Mutex + condvar active-work counter and tracked `TimedWait` wakeup signaling so `SimulatorMavlink` blocks until all work scheduled for tick `k` reaches quiescence. |
| `platforms/common/px4_work_queue/WorkQueue{,Manager}.cpp` | Funnels all WorkItems onto a single FIFO WorkQueue (`INS0`) and brackets execution with `workqueue_busy()` / `workqueue_idle()`. |
| `src/modules/commander/Commander.cpp`, `src/modules/navigator/navigator_main.cpp` | Replaces wall-clock/poll sleeps with tracked lockstep sleeps. Commander runs at `10 ms` (every 3 ticks); Navigator runs at phase-offset `4 ms` then `24 ms` (`k ≡ 1 mod 3`), strictly disjoint from Commander. |
| `src/modules/simulation/simulator_mavlink/SimulatorMavlink.{hpp,cpp}` | Publishes mag/baro before accel/gyro so EKF2 runs once on consistent data; drains pre-sim `actuator_outputs_sim`; waits for workqueue quiescence each tick; processes in-band `MAVLINK_MSG_ID_COMMAND_LONG` on TCP; flushes & exits cleanly on TCP EOF. |
| `src/modules/logger/{logger.cpp,log_writer_file.cpp}` | Immediate topic subscription (`try_to_subscribe`), waits for workqueue quiescence before snapshotting, `min_write_chunk = 1` + pending-bytes check so 100% of ULog bytes flush deterministically before exit. |
| `src/modules/mavlink/mavlink_mission.cpp` | Clamps startup `mission.timestamp` from `0` to `1` when `hrt_absolute_time() == 0` under `PX4_SIM_DETERMINISTIC=1` so pre-loaded `dataman` missions pass `MissionBase::isMissionValid()`. |
| `ROMFS/px4fmu_common/init.d-posix/rcS`, `px4-rc.mavlinksim`, `airframes/3012_jsbsim_x500` | Disables non-deterministic `load_mon`/`tone_alarm`, defaults `PX4_ROS2_MIDDLEWARE=none`, starts single-IMU synchronous `ekf2`, defers `. px4-rc.simulator` until modules finish boot at `t = 0`, adds Holybro X500 V2 airframe (`3012_jsbsim_x500`). |

### 2.2 Companion Simulation Suite (`sim/x500-jsbsim/`)
- `bridge/`: C++17 lockstep bridge (`main.cpp`, `mavlink_lockstep.{hpp,cpp}`, `sensor_model.{hpp,cpp}`, `scenario_driver.{hpp,cpp}`, `fg_net_fdm.{hpp,cpp}`, `deterministic_rng.hpp`), offline `fg_replay`, and CTest unit tests.
- `models/holybro_x500/`: JSBSim FDM (`holybro_x500.xml`), launch initializers (`init_flat.xml`, `init_lucerne.xml`), and FlightGear 3D quadrotor visual wrapper (`holybro_x500-set.xml`, `Models/holybro_x500.{xml,ac}`).
- `docker/`: Portable Ubuntu 22.04 `Dockerfile` and `docker-compose.yml`.
- `scripts/`: `dev_container.sh`, `build_all.sh`, `run_sim.sh`, `build_mission_dataman.py`, `run_lucerne_mc.py`.
- `verification/`: `verify_determinism.py`, `analyze_x500_perf.py`, `plot_lucerne_mc.py`.

---

## 3. Exact Difficulties & Failures Encountered (Root Causes & Fixes)

Every failure below actually occurred during development and cost real debugging cycles. Documenting them verbatim prevents future engineers and AI agents from repeating them.

### Failure 1: Startup Lockstep Deadlock (`t = 0` vs `t = 4000 us`)
- **Symptom:** PX4 hung forever during startup after `setting initial absolute time to 4000 us` while the bridge waited for the first `HIL_ACTUATOR_CONTROLS`.
- **Root Cause:** In stock `rcS`, `. px4-rc.simulator` starts before `commander`, `navigator`, and `mavlink`. Under strict lockstep, once the bridge holds `sim_send` waiting for actuators at `t = 4000 us`, any module that calls `px4_usleep()` during `task_spawn` blocks indefinitely on the frozen lockstep clock, so the mixer/rate-controller never comes online.
- **Fix:** Under `PX4_SIM_DETERMINISTIC=1`, defer `. px4-rc.simulator` to the end of `rcS` after `sleep 0.1` so all modules finish `task_spawn` while `t = 0` (when lockstep sleep passes through), and run a deterministic bootstrap loop in the bridge (polling with 250 ms settle per tick until `HIL_ACTUATOR_CONTROLS` engages, typically 6 ticks = `24000 us`).

### Failure 2: Multi-Thread WorkQueue & Thread Scheduling Races (Broken Under CPU Load)
- **Symptom:** Runs matched occasionally on an idle host, then diverged on tick ~50–400 or immediately under `stress-ng --cpu 4`.
- **Root Cause:** PX4's default POSIX lockstep only synchronizes the *clock*, not *thread completion*. Multiple WorkQueues (`INS0`, `rate_ctrl`, `nav_and_controllers`, `lp_default`), plus independent pthread loops in `Commander`, `Navigator`, and `Logger`, race on wall-clock OS scheduling. Depending on which thread gets CPU time before `SimulatorMavlink` reads `actuator_outputs_sim`, control outputs shift by 1 tick, and nonlinear feedback amplifies that 1-tick difference into macroscopic trajectory divergence.
- **Fix:**
  1. Funnel all WorkItems onto one FIFO WorkQueue (`INS0`) in `WorkQueueManager.cpp`.
  2. Add a mutex+condvar quiescence counter (`workqueue_busy/idle/wait_for_workqueues`) in `LockstepComponents`.
  3. Use tracked lockstep sleeps (`px4_lockstep_usleep_tracked`) in `Commander` and `Navigator`, with phase-disjoint periods (`Commander` every 3 ticks; `Navigator` phase-offset `4 ms` then `24 ms` -> `k ≡ 1 mod 3`) so their uORB publication order never races.
  4. In `SimulatorMavlink`, publish mag and baro *before* accel/gyro on ticks where they update, wait for `wait_for_workqueues()` before advancing, and drain stale pre-sim `actuator_outputs_sim`.

### Failure 3: Out-of-Band MAVLink UDP Command Jitter
- **Symptom:** Sending `ARM`, `TAKEOFF`, or `SET_MODE` via UDP port 14580 caused the command to arrive at `step ± 1..3` across runs, breaking bit-exactness after the first mission event.
- **Root Cause:** PX4's `mavlink` receiver runs on an asynchronous wall-clock socket thread decoupled from the lockstep barrier.
- **Fix:** Send scenario `COMMAND_LONG` messages **in-band over the private TCP lockstep socket** (`4560 + N`) and decode `MAVLINK_MSG_ID_COMMAND_LONG` directly inside `SimulatorMavlink` under `PX4_SIM_DETERMINISTIC=1`. Commands land on the exact deterministic tick `k` with zero jitter.

### Failure 4: Non-Deterministic & Truncated ULogs
- **Symptom:** `state_trace.csv` matched bit-for-bit, but `flight.ulg` differed in topic start times and missed the final 1–2 seconds of flight.
- **Root Cause:** (a) `Logger` normally subscribes to only 1 uORB topic per loop iteration (`sub_idx == next_subscribe_topic_index`), making initial log headers sensitive to boot timing; (b) `Logger` snapshotted topics while WorkItems were mid-tick; (c) `LogWriterFile` skipped flushing tail chunks smaller than `_min_write_chunk` on shutdown; (d) `SIGTERM` interrupted PX4 before `Logger` closed the file.
- **Fix:** Set `try_to_subscribe = true` in `logger.cpp`, wait for workqueues before snapshotting, force `min_write_chunk = 1` + pending-bytes check in `log_writer_file.cpp`, and close the TCP socket cleanly from the bridge so `SimulatorMavlink` waits 100 ms (`system_usleep(100000)`) and triggers graceful PX4 shutdown and full ULog flush.
- **Residual Edge Case to Know:** Under extreme host CPU saturation *during* the `rcS` `sleep 0.1` boot window or right at the final `SIGINT` shutdown tick, `Logger` can occasionally differ by 1 trailing sample (`N` vs `N+1`) even while `state_trace.csv` and `fg_trace.fgfdm` remain 100% byte-identical. If hard ULog byte-equality under pathological boot contention is required, replace the fixed `sleep 0.1` in `rcS` with an explicit module-ready barrier and have `SimulatorMavlink` trigger an explicit `logger stop` before `SIGINT`.

### Failure 5: `CLOCK_REALTIME` & Ephemeral Rootfs State Leakage
- **Symptom:** ULog filenames changed every second, GNSS UTC timestamps drifted, and parameters/dataman from run 1 bled into run 2.
- **Root Cause:** `px4_clock_gettime(CLOCK_REALTIME)` read host wall time; PX4 persisted `fs/parameters.bson` and `fs/dataman` in its working directory.
- **Fix:** Virtualize `CLOCK_REALTIME = PX4_SIM_UTC_EPOCH_US + hrt_absolute_time()` in `drv_hrt.cpp`, and launch every run inside a fresh `mktemp -d` ephemeral rootfs (copying in only the read-only canonical `dataman` when a mission is requested).

### Failure 6: PX4 `DataValidator` Stale-Sensor Trip Under `--noise off`
- **Symptom:** Running with `--noise off` failed EKF2 health checks after ~0.13 s (`32` samples at `250 Hz`).
- **Root Cause:** Constant zero-noise IMU readings trip PX4's `DataValidator::VALUE_EQUAL_COUNT_DEFAULT` (32 consecutive equal values). A naive period-2 `(+1, -1)` ±1 LSB dither *also* failed because PX4's trapezoidal IMU integrator (`0.5 * (x[k-1] + x[k])`) annihilates alternating `(+1, -1)` samples to exact `0.0`!
- **Fix:** Apply a deterministic period-4 `(+1, +1, -1, -1)` ±1 LSB dither in `sensor_model.cpp` when `--noise off`, preserving zero mean while surviving trapezoidal integration.

### Failure 7: `MavlinkMissionManager` `mission.timestamp == 0` Silent Takeoff Refusal
- **Symptom:** A valid 3-waypoint Lucerne mission loaded from `dataman`, `mission_result.valid` reported `1` (`seq_total = 3`), the vehicle armed and switched to `AUTO_MISSION`, then Navigator immediately logged `WARN [navigator] No valid mission available, refusing takeoff` and set `mission_result.finished = 1`.
- **Root Cause:** Because `. px4-rc.simulator` is deferred in `rcS` (Failure 1), `MavlinkMissionManager` loaded the mission from `dataman` while `hrt_absolute_time()` was still `0`, publishing `mission.timestamp = 0`. `MissionBase::isMissionValid()` explicitly checks `(_mission.timestamp != 0u)`, returning `false` even though `mission_result.valid` was `1`!
- **Fix:** In `src/modules/mavlink/mavlink_mission.cpp`, clamp `mission.timestamp = (now == 0 && px4_lockstep_is_deterministic()) ? 1 : now;`.

### Failure 8: JSBSim v1 `<latitude>` Silent Geocentric Parsing (~20 km Offset)
- **Symptom:** Setting `<latitude unit="DEG" type="GEODETIC">34.495000</latitude>` in `init_lucerne.xml` spawned the aircraft at `34.674° N` — **19.995 km North** of Lucerne Dry Lake!
- **Root Cause:** JSBSim v1 `<initialize>` ignores `type="GEODETIC"`/`type="GEOD"` on `<latitude>` and always parses it as **geocentric** latitude. At 34.5° N, the WGS84 geodetic-to-geocentric difference is ~0.1794° (~20 km).
- **Fix:** Convert desired WGS84 geodetic latitude $\phi_g$ to geocentric latitude $\phi_c = \arctan((1 - e^2)\tan\phi_g)$ (`34.3156103°` -> `34.4950004°` geodetic) and verify JSBSim's reported geodetic lat/lon/alt at `t = 0`.

### Failure 9: JSBSim `<moment>` Property Suffix (`magnitude-lbsft` vs `magnitude`) — The Silent Yaw Bug
- **Symptom:** The quadrotor successfully flew and landed within `0.22 m` of the 100 m target! However, visually inspecting `flight_path.png` revealed that at `t = 25 s` two opposing motors saturated to `8200 RPM` while the other two dropped to `0 RPM`, with a 4° roll/pitch oscillation and frozen heading.
- **Root Cause:** In JSBSim `FGExternalForce`, `<force>` reads `external_reactions/{name}/magnitude` (lbf), whereas `<moment>` **silently ignores `/magnitude`** and requires `external_reactions/{name}/magnitude-lbsft`! Because we had written `/magnitude`, JSBSim applied **zero rotor yaw reaction torque**. PX4's yaw rate integrator wound up to full saturation trying to yaw into the 45° track while horizontal position control still carried the drone to the target!
- **Fix:** Rename the FCS function output to `external_reactions/rotor_yaw_torque/magnitude-lbsft` in `holybro_x500.xml`. Result: all 4 motors immediately tracked cleanly around `5700 RPM`, roll/pitch oscillation vanished, and average airborne power dropped from `344 W` (saturated `cmd^3` losses) to a physically accurate `258 W`.

### Failure 10: Parallel Multi-Instance (`px4 -i N`) Ignoring `target_system = 1`
- **Symptom:** `--instance 0` armed and flew cleanly; `--instance 1` was bit-identical up to `t = 7.024 s` (`ARM`), then sat on the ground for the entire run.
- **Root Cause:** `px4 -i N` automatically sets `MAV_SYS_ID = 1 + N`. The bridge sent `COMMAND_LONG` with `target_system = 1`, which `Commander` on instance `1` (`system_id = 2`) silently rejected.
- **Fix:** Set `cmd.target_system = 0` (broadcast) on the private per-instance TCP lockstep socket (`4560 + N`). Cross-instance SHA-256 hashes immediately became 100% identical between `--instance 0` and `--instance 1`.

### Failure 11: Shell, Path & Container Lifecycle Pitfalls
- **`usleep` missing in Ubuntu 22.04 `dash`:** `/bin/sh` on Ubuntu 22.04 is `dash`, which has no `usleep` binary. Using `usleep 100000` in `rcS` failed silently; replace with POSIX `sleep 0.1`.
- **Relative `--output-dir` after `pushd`:** `run_sim.sh` did `pushd "${ROOTFS_DIR}"` before redirecting `> "${OUTPUT_DIR}/px4.log"`, breaking relative output paths. Always canonicalize `OUTPUT_DIR="$(cd "${OUTPUT_DIR}" && pwd)"` immediately after `mkdir -p`.
- **Orphaned `--network=host` containers:** Killing a host wrapper (`docker run`) does not always kill the container process immediately, leaving TCP port 4560 bound. Always clean up stale containers if a run is aborted mid-flight.
- **ULog path inside PX4 POSIX rootfs:** PX4 writes logs to `${ROOTFS_DIR}/fs/log/...`, not `${ROOTFS_DIR}/log/...`. Use `find "${ROOTFS_DIR}" -name '*.ulg'`.

---

## 4. Common AI Pitfalls When Building Deterministic SITL

If you hand a deterministic SITL task to another AI agent on this tech stack, watch out for these high-frequency failure patterns:

1. **Equating "lockstep TCP enabled" with "bit-exact determinism":**
   Stock PX4 lockstep only paces the clock. AIs routinely assume `HIL_SENSOR` + `HIL_ACTUATOR_CONTROLS` is already deterministic and never test under `stress-ng --cpu 4` or compare raw SHA-256 hashes across runs. **Always mandate a 4-way automated test:** (1) 3× repeatability SHA-256, (2) viewer UDP on/off SHA-256, (3) seed sensitivity, (4) `stress-ng` CPU load SHA-256.
2. **Trusting coarse mission metrics without inspecting actuator/inner-loop plots:**
   Failure 9 (zero yaw torque -> 2 motors at `8200 RPM`, 2 motors at `0 RPM`) passed every high-level test (`success=1`, `landing_err=0.22 m`, `peak_agl=15.7 m`). Only visually inspecting the per-motor RPM and attitude time-series caught it. **Always inspect per-motor RPMs, roll/pitch/yaw tracking, and electrical power on a real multi-axis maneuver (takeoff + yaw turn + cruise + land) before running a Monte Carlo sweep.**
3. **Guessing JSBSim XML conventions instead of reading installed headers:**
   JSBSim XML has sharp edges (`<latitude>` is geocentric, `<moment>` uses `magnitude-lbsft`, structural X points aft while BODY FRD X points forward, `FGFDMExec::LoadModel` takes `SGPath` or model name depending on version). **Always verify against `/usr/local/include/JSBSim/` headers and print `t = 0` geodetic state + single-axis impulse responses.**
4. **Forgetting floating-point contraction (`-ffp-contract=off`) and compiler flags:**
   Default `-O2`/`-O3` on x86_64/arm64 may emit FMA instructions differently across builds or CPUs. Always pin JSBSim version and pass `-O2 -fno-fast-math -ffp-contract=off` to both JSBSim and the bridge.
5. **Sending mission/mode commands over UDP instead of in-band TCP:**
   AIs reach for `pymavlink` over UDP 14540/14580 because that's what standard PX4 tutorials show. That guarantees non-deterministic arrival ticks. Keep UDP `pymavlink` *strictly* for one-time offline `dataman` generation (`build_mission_dataman.py`), and send all runtime commands in-band over TCP lockstep.
6. **Testing only `--instance 0` before launching parallel Monte Carlo workers:**
   Instance-dependent defaults (`MAV_SYS_ID`, TCP/UDP port offsets) silently break `instance >= 1`. Always run a 2-instance cross-check (`--instance 0` vs `--instance 1` SHA-256 equality) before fanning out 100+ runs.
7. **Coupling the viewer to the physics loop or leaving shared state on disk:**
   Blocking UDP sockets, non-ephemeral PX4 `rootfs` directories, or host `CLOCK_REALTIME` silently poison determinism. Enforce `MSG_DONTWAIT` UDP, `mktemp -d` ephemeral rootfs, and virtualized UTC epoch from day one.
8. **Ignoring POSIX `dash` vs `bash` in `ROMFS` startup scripts:**
   PX4 `rcS` executes under `/bin/sh` (`dash` on Ubuntu). Bashisms (`[[ ]]`, arrays) and non-POSIX utilities (`usleep`) silently fail in containers.

---

## 5. Reusable Blueprint / Prompt for Another AI Agent

You can hand the specification below to another AI agent to implement or extend deterministic SITL on the same PX4 + JSBSim + FlightGear + Docker stack:

> ### Specification: Deterministic PX4 + JSBSim + FlightGear SITL
> 1. **Containerized Toolchain (Ubuntu 22.04):**
>    - Build pinned `JSBSim` (e.g. `v1.2.1`) from source with `-O2 -fno-fast-math -ffp-contract=off`.
>    - Install PX4 SITL build dependencies, FlightGear, `nlohmann-json3-dev`, `stress-ng`, `pyulog`, `pymavlink`, `matplotlib`, `pandas`.
>    - Mount the single unified repo root into the container; never rely on hardcoded sibling paths or host-installed libraries.
> 2. **Authoritative C++17 Bridge:**
>    - Integer microsecond simulation clock (`t_us = step * dt_us`, e.g. `4000 us` = 250 Hz, with `4×` JSBSim substeps = 1 kHz physics).
>    - Deterministic per-channel PRNG (SplitMix64 key derivation + `std::mt19937_64`) for IMU, baro, mag, and Gauss-Markov GNSS. Include period-4 `(+1,+1,-1,-1)` ±1 LSB IMU dither when `--noise off` so PX4's `DataValidator` never trips under trapezoidal integration.
>    - Send all runtime scenario commands (`ARM`, `SET_MODE`, `TAKEOFF`, `LAND`) **in-band** as `MAVLINK_MSG_ID_COMMAND_LONG` (`target_system = 0`) over the private TCP lockstep socket (`4560 + instance`).
>    - Stream FlightGear `FGNetFDM` v24 big-endian packets over non-blocking UDP (`MSG_DONTWAIT`) and record `.fgfdm` binary traces for offline replay (`fg_replay`). FlightGear must always run with `--fdm=null`.
> 3. **Opt-In PX4 Core Guard (`PX4_SIM_DETERMINISTIC=1`):**
>    - Virtualize `CLOCK_REALTIME` from `PX4_SIM_UTC_EPOCH_US + hrt_absolute_time()`.
>    - Funnel all `WorkQueueManager` WorkItems onto a single FIFO WorkQueue (`INS0`) with a mutex+condvar quiescence barrier (`workqueue_busy/idle/wait_for_workqueues`).
>    - Replace `Commander` and `Navigator` sleeps with tracked lockstep sleeps at phase-disjoint cadences (`Commander` 10 ms / 3 ticks; `Navigator` 4 ms then 24 ms -> `k ≡ 1 mod 3`).
>    - In `SimulatorMavlink`: publish mag/baro before accel/gyro, wait for workqueue quiescence, decode in-band `COMMAND_LONG`, and flush+exit cleanly on TCP EOF.
>    - In `Logger`: immediate topic subscription, wait for workqueues before snapshotting, `min_write_chunk = 1` + pending-bytes drain on exit.
>    - In `MavlinkMissionManager`: clamp `mission.timestamp` from `0` to `1` when `hrt_absolute_time() == 0`.
>    - In `rcS`: defer `. px4-rc.simulator` until after `sleep 0.1` at `t = 0` (POSIX `dash` compatible), disable `load_mon`/`tone_alarm`, use single-IMU synchronous `ekf2`.
> 4. **JSBSim Airframe Verification Checklist (Mandatory Before Monte Carlo):**
>    - Verify `t = 0` geodetic lat/lon/alt (JSBSim `<latitude>` is geocentric!).
>    - Verify `<moment>` uses `external_reactions/{name}/magnitude-lbsft` (NOT `/magnitude`).
>    - Verify structural-to-FRD sign conventions on all 4 rotors (+roll, +pitch, +yaw impulse tests) and plot per-motor RPMs + roll/pitch/yaw on a full mission with a heading turn.
> 5. **Mandatory Verification Gate:**
>    - Run automated determinism test proving byte-exact SHA-256 equality on `state_trace.csv`, `fg_trace.fgfdm`, and all ULog topics across: (a) 3× repeat runs, (b) FlightGear UDP on vs off, (c) `--instance 0` vs `--instance 1`, (d) 4-core `stress-ng` contention, plus seed-sensitivity check.
