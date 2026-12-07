# Engineering Memo: Cross-ISA Bit-Exact Deterministic PX4 + JSBSim + FlightGear SITL (LX4 / Holybro X500 V2)

**Date:** 2026-12-06  
**Repository:** `https://github.com/Brasilius/LX4.git` (rebased on `PX4/PX4-Autopilot` `bb0178fcc4`)  
**Tech Stack:** PX4-Autopilot SITL (`px4_sitl_default`), JSBSim `v1.2.1` (C++17 `libJSBSim`), INRIA `CORE-MATH` (`e2e6db2d8dcb`, 48 correctly-rounded `libm` overrides), FlightGear (`--fdm=null` passive viewer), Ubuntu 22.04 Docker/Podman, Python (`pyulog`, `pymavlink`, `matplotlib`, `pandas`)

---

## 1. Executive Summary

This memo documents the design, implementation, failure modes, cross-architecture breakthroughs, and hard-won lessons from building a **strictly bit-exact deterministic Software-In-The-Loop (SITL)** simulation of the **Holybro X500 V2** quadrotor over **JSBSim** with **FlightGear** strictly decoupled as a passive visual viewer.

The system achieves three verified milestones:
1. **Cross-ISA (x86_64 ↔ ARM64) bit-exact determinism at native speed:** Running the exact same scenario and seed on an **x86_64 host** and a separate **ARM64 host (`helios`)** produces **byte-identical SHA-256 digests** across a full 63.56-second, 15,884-step, 100 m autonomous takeoff–cruise–land flight (`state_trace.csv` + `fg_trace.fgfdm`), across repeated runs, across FlightGear GUI/UDP on vs off, across parallel `px4 -i <N>` instances, and under heavy 4-core CPU contention (`stress-ng --cpu 4`, including `ulg_topics_eq=True`).
2. **Zero-host-toolchain portability:** Everything builds and runs inside a portable Ubuntu 22.04 Docker/Podman container (`./sim/x500-jsbsim/scripts/dev_container.sh setup`) on both x86_64 and ARM64.
3. **High-throughput Monte Carlo validation:** Validated with a **120-run deterministic Monte Carlo campaign** at Lucerne Dry Lake, CA (100 m autonomous takeoff–cruise–land under 0–8 m/s wind, gusts, mass/thrust/SOC/heading/GNSS perturbations): **120/120 success (`100%`)**, `CEP50 = 0.394 m`, `CEP95 = 0.929 m`, executed in `138.1 s` wall clock across 6 parallel instances.

### Verified Cross-ISA (x86_64 ↔ ARM64) Proof Table

| Verification Artifact | x86_64 (local, 5/5 runs) | ARM64 (`helios`) | Result |
|---|---|---|---|
| `bridge_unit_tests` cross-ISA math digest | `0xd1accd2b66d969fd` | `0xd1accd2b66d969fd` | **EXACT** |
| `idle_ground_10s.json` `state_trace.csv` | `815a1812c323` | `815a1812c323` | **EXACT** |
| `idle_ground_10s.json` `fg_trace.fgfdm` | `1bd80d373e87` | `1bd80d373e87` | **EXACT** |
| `verify_determinism.py --with-stress` (4-way) | **4/4 PASS** (`ulg_topics_eq=True`) | **4/4 PASS** (`ulg_topics_eq=True`) | **EXACT** |
| **100 m Lucerne autonomous flight** `state_trace.csv` (`--seed 1001`, 63.56 s) | `1f6557f60e4be56cf1181036a1cc52950b891cda37689ebcdad925b2fb9cfe18` | `1f6557f60e4be56cf1181036a1cc52950b891cda37689ebcdad925b2fb9cfe18` | **EXACT** |
| **100 m Lucerne autonomous flight** `fg_trace.fgfdm` (`--seed 1001`, 63.56 s) | `52835bae28383c12cfadfd54f78d8ad3d5e2f017f716e532af3d302ed23ccd7f` | `52835bae28383c12cfadfd54f78d8ad3d5e2f017f716e532af3d302ed23ccd7f` | **EXACT** |

---

## 2. Final System Architecture

```text
+-----------------------------------------------------------------------------+
|  Ubuntu 22.04 Container (lx4-x500-jsbsim:ubuntu22.04, x86_64 & arm64)       |
|  - Strict IEEE-754: -ffp-contract=off -fno-reciprocal-math -fno-fast-math   |
|                     -fno-builtin-sincos (JSBSim + bridge + PX4 SITL)        |
|  - Correctly-rounded libm: /usr/local/lib/libcoremath_override.so           |
|    (48 binary64/binary32 functions from pinned INRIA CORE-MATH)             |
|                                                                             |
|  +---------------------------------+     TCP 4560+N (1:1 Lockstep)          |
|  | jsbsim_px4_bridge (C++17)       | <====================================> |
|  | - Integer clock: t_us = k*4000  |  HIL_SENSOR (250 Hz) + HIL_GPS (10 Hz) |
|  | - 4x JSBSim substeps (1 kHz)    |  + in-band COMMAND_LONG (sysid=0)      |
|  | - SplitMix64 + mt19937_64 PRNG  |  <-- HIL_ACTUATOR_CONTROLS             |
|  | - Records state_trace.csv       |                                        |
|  | - Records fg_trace.fgfdm        |     +------------------------------+   |
|  +---------------+-----------------+     | PX4 SITL (px4 -i N)          |   |
|                  | UDP 5550 (MSG_DONTWAIT)| PX4_SIM_DETERMINISTIC=1      |   |
|                  v (fire-and-forget)     | - Virtualized CLOCK_REALTIME |   |
|  +---------------------------------+     | - Single FIFO WorkQueue(INS0)|   |
|  | FlightGear Viewer (--fdm=null)  |     | - Tracked work_hrtthread     |   |
|  | Zero feedback into sim/PX4      |     | - Phase-disjoint Cmd/Nav     |   |
|  +---------------------------------+     | - Sync 1:1 Logger handshake  |   |
|                                          | - Airframe 3012_jsbsim_x500  |   |
|                                          +------------------------------+   |
+-----------------------------------------------------------------------------+
```

### 2.1 Minimal Opt-In Changes in PX4-Autopilot (`PX4_SIM_DETERMINISTIC=1`)
All runtime PX4 modifications are guarded behind `px4_lockstep_is_deterministic()` (`PX4_SIM_DETERMINISTIC=1`) so standard PX4 SITL behavior is completely untouched when unset:

| File(s) | Purpose |
|---|---|
| `platforms/posix/cmake/px4_impl_os.cmake`, `platforms/posix/CMakeLists.txt` | Adds `-ffp-contract=off -fno-reciprocal-math -fno-fast-math -fno-builtin-sincos` for POSIX SITL (overriding `-freciprocal-math` and ARM64 FMA contraction) and links `libcoremath_override.so` ahead of `-lm` when present. |
| `src/drivers/drv_hrt.h`, `platforms/posix/src/px4/common/drv_hrt.cpp` | Virtualized `CLOCK_REALTIME` (`PX4_SIM_UTC_EPOCH_US + hrt_absolute_time()`), `px4_lockstep_is_deterministic()`, `workqueue_busy/idle/wait_for_workqueues()`, `px4_lockstep_usleep_tracked()`, `px4_lockstep_hrt_usleep_tracked()`, and synchronous `Logger` barrier APIs (`logger_wait/step/unregister/wait_for_logger_ready`). |
| `platforms/posix/src/px4/common/lockstep_scheduler/{include,src}/lockstep_{components,scheduler}.{h,cpp}` | Mutex + condvar active-work counter, tracked `TimedWait` wakeup signaling, and synchronous 1:1 `Logger` step + startup ready barrier. |
| `platforms/common/px4_work_queue/WorkQueue{,Manager}.cpp` | Funnels all WorkItems onto a single FIFO WorkQueue (`INS0`) and brackets execution with `workqueue_busy()` / `workqueue_idle()`. |
| `platforms/common/work_queue/hrt_thread.c` | Tracks `work_hrtthread` via `px4_lockstep_hrt_usleep_tracked()` so all HRT callouts (`Sensors::ScheduleDelayed`, etc.) run synchronously before `update_sensors()` on every tick. |
| `src/modules/commander/Commander.cpp`, `src/modules/navigator/navigator_main.cpp` | Replaces wall-clock/poll sleeps with tracked lockstep sleeps. Commander runs at `10 ms` (every 3 ticks); Navigator runs at phase-offset `4 ms` then `24 ms` (`k ≡ 1 mod 3`), strictly disjoint from Commander. |
| `src/modules/simulation/simulator_mavlink/SimulatorMavlink.{hpp,cpp}` | Waits for `Logger` ready barrier before `send_heartbeat()`; publishes mag/baro before accel/gyro; waits for workqueues + steps `Logger` synchronously on every tick; handles in-band `MAVLINK_MSG_ID_COMMAND_LONG` on TCP; cleanly unregisters `Logger`, flushes, and exits on TCP EOF. |
| `src/modules/logger/{logger.cpp,log_writer_file.cpp}` | Immediate topic subscription (`try_to_subscribe`), synchronous `px4_lockstep_logger_wait(20)` step handshake (bypassing async `px4_poll`), `min_write_chunk = 1` + pending-bytes check so 100% of ULog bytes flush deterministically before exit. |
| `src/modules/mavlink/mavlink_mission.cpp` | Clamps startup `mission.timestamp` from `0` to `1` when `hrt_absolute_time() == 0` under `PX4_SIM_DETERMINISTIC=1` so pre-loaded `dataman` missions pass `MissionBase::isMissionValid()`. |
| `ROMFS/px4fmu_common/init.d-posix/rcS`, `px4-rc.mavlinksim`, `airframes/3012_jsbsim_x500` | Disables non-deterministic `load_mon`/`tone_alarm`, defaults `PX4_ROS2_MIDDLEWARE=none`, starts single-IMU synchronous `ekf2`, defers `. px4-rc.simulator` until modules finish boot at `t = 0`, adds Holybro X500 V2 airframe (`3012_jsbsim_x500`). |

### 2.2 Companion Simulation Suite (`sim/x500-jsbsim/`)
- `bridge/`: C++17 lockstep bridge (`main.cpp`, `mavlink_lockstep.{hpp,cpp}`, `sensor_model.{hpp,cpp}`, `scenario_driver.{hpp,cpp}`, `fg_net_fdm.{hpp,cpp}`, `deterministic_rng.hpp`), offline `fg_replay`, and CTest unit tests (including FMA-off and cross-ISA math digest checks).
- `models/holybro_x500/`: JSBSim FDM (`holybro_x500.xml`), launch initializers (`init_flat.xml`, `init_lucerne.xml`), and FlightGear 3D quadrotor visual wrapper (`holybro_x500-set.xml`, `Models/holybro_x500.{xml,ac}`).
- `docker/`: Portable Ubuntu 22.04 `Dockerfile`, `docker-compose.yml`, `coremath_override.c`, and `build_coremath.sh`.
- `scripts/`: `dev_container.sh`, `build_all.sh`, `run_sim.sh`, `build_mission_dataman.py`, `run_lucerne_mc.py`.
- `verification/`: `verify_determinism.py`, `analyze_x500_perf.py`, `plot_lucerne_mc.py`.

---

## 3. Exact Difficulties, Failures & Cross-ISA Breakthroughs (Root Causes & Fixes)

Every failure below actually occurred during development and cross-architecture testing on x86_64 and ARM64 (`helios`). Documenting them verbatim prevents future engineers and AI agents from repeating them.

### Failure 1: Startup Lockstep Deadlock (`t = 0` vs `t = 4000 us`)
- **Symptom:** PX4 hung forever during startup after `setting initial absolute time to 4000 us` while the bridge waited for the first `HIL_ACTUATOR_CONTROLS`.
- **Root Cause:** In stock `rcS`, `. px4-rc.simulator` starts before `commander`, `navigator`, and `mavlink`. Under strict lockstep, once the bridge holds `sim_send` waiting for actuators at `t = 4000 us`, any module that calls `px4_usleep()` during `task_spawn` blocks indefinitely on the frozen lockstep clock, so the mixer/rate-controller never comes online.
- **Fix:** Under `PX4_SIM_DETERMINISTIC=1`, defer `. px4-rc.simulator` to the end of `rcS` so all modules finish `task_spawn` while `t = 0`, wait on `px4_lockstep_wait_for_logger_ready()` before sending `HEARTBEAT`, and run a deterministic bootstrap loop in the bridge until `HIL_ACTUATOR_CONTROLS` engages (locked cleanly to **5 ticks = `20000 us`**).

### Failure 2: Multi-Thread WorkQueue & Thread Scheduling Races (Broken Under CPU Load)
- **Symptom:** Runs matched occasionally on an idle host, then diverged on tick ~50–400 or immediately under `stress-ng --cpu 4`.
- **Root Cause:** PX4's default POSIX lockstep only synchronizes the *clock*, not *thread completion*. Multiple WorkQueues (`INS0`, `rate_ctrl`, `nav_and_controllers`, `lp_default`), plus independent pthread loops in `Commander`, `Navigator`, `work_hrtthread`, and `Logger`, race on wall-clock OS scheduling.
- **Fix:**
  1. Funnel all WorkItems onto one FIFO WorkQueue (`INS0`) in `WorkQueueManager.cpp`.
  2. Add a mutex+condvar quiescence counter (`workqueue_busy/idle/wait_for_workqueues`) in `LockstepComponents`.
  3. Use tracked lockstep sleeps (`px4_lockstep_usleep_tracked`) in `Commander` and `Navigator`, with phase-disjoint periods (`Commander` every 3 ticks; `Navigator` phase-offset `4 ms` then `24 ms` -> `k ≡ 1 mod 3`) so their uORB publication order never races.
  4. In `SimulatorMavlink`, publish mag and baro *before* accel/gyro on ticks where they update, wait for `wait_for_workqueues()` before advancing, and drain stale pre-sim `actuator_outputs_sim`.

### Failure 3: Out-of-Band MAVLink UDP Command Jitter
- **Symptom:** Sending `ARM`, `TAKEOFF`, or `SET_MODE` via UDP port 14580 caused the command to arrive at `step ± 1..3` across runs, breaking bit-exactness after the first mission event.
- **Root Cause:** PX4's `mavlink` receiver runs on an asynchronous wall-clock socket thread decoupled from the lockstep barrier.
- **Fix:** Send scenario `COMMAND_LONG` messages **in-band over the private TCP lockstep socket** (`4560 + N`) and decode `MAVLINK_MSG_ID_COMMAND_LONG` directly inside `SimulatorMavlink` under `PX4_SIM_DETERMINISTIC=1`. Commands land on the exact deterministic tick `k` with zero jitter.

### Failure 4: Non-Deterministic ULogs, ARM64 `Logger` Sample Drops, and `exit(0)` Condvar Hang
- **Symptom (Stage 1 — x86_64):** `state_trace.csv` matched bit-for-bit, but `flight.ulg` differed in topic start times and missed tail bytes on shutdown.
- **Symptom (Stage 2 — ARM64 `helios`):** Even with immediate subscription and `min_write_chunk = 1`, ARM64 failed `ulg_topics_eq` (`vehicle_attitude` shape `1456` vs `2108`) because `Logger` used asynchronous `px4_poll(fds, 1, 20)` outside the lockstep barrier and coalesced high-rate topics when ARM64 ran lockstep ticks faster than `Logger` drained.
- **Symptom (Stage 3 — `stress-ng` + shutdown):** Adding a synchronous `std::condition_variable` handshake (`logger_wait`/`logger_step`) fixed ARM64 Tests 1–3, **but revealed two subtle bugs**:
  1. At `exit(0)` (`boards/px4/sitl/src/board_shutdown.cpp`), C++ static destructors ran `~LockstepComponents()` -> `~condition_variable()` while `Logger` was still blocked inside `_logger_cv.wait_for()`, causing an 8-second hang until `SIGTERM`.
  2. Under `stress-ng --cpu 4` on ARM64, `Logger` took >250 ms during `rcS` to open `00_00_00.ulg`, so `SimulatorMavlink` started ticking while `_logger_registered == false`, dropping the first ~3 s (`645` samples) of logging!
- **Final Fix (100% deterministic ULogs on both x86_64 and ARM64 under `stress-ng`):**
  1. `try_to_subscribe = true` in `logger.cpp` + `min_write_chunk = 1` + pending-bytes drain in `log_writer_file.cpp`.
  2. Synchronous 1:1 `logger_wait(20)` / `logger_step()` handshake in `LockstepComponents`: `SimulatorMavlink` steps `Logger` right after `px4_lockstep_wait_for_workqueues()` on every tick and waits for `Logger` to complete its snapshot before advancing.
  3. Explicit startup barrier `px4_lockstep_wait_for_logger_ready(10000)` in `SimulatorMavlink::send()` right before `send_heartbeat()`, guaranteeing `Logger` has opened its ULog file and entered `logger_wait()` before tick 1 regardless of CPU load.
  4. Explicit `_logger_shutdown` flag + `px4_lockstep_logger_unregister()` called right after `SIGINT` in `SimulatorMavlink` so `Logger` exits `_logger_cv` cleanly in <10 ms before `exit(0)` runs static destructors.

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
- **`usleep` missing in Ubuntu 22.04 `dash`:** `/bin/sh` on Ubuntu 22.04 is `dash`, which has no `usleep` binary. Replace with POSIX `sleep 0.25`.
- **Relative `--output-dir` after `pushd`:** `run_sim.sh` did `pushd "${ROOTFS_DIR}"` before redirecting `> "${OUTPUT_DIR}/px4.log"`, breaking relative output paths. Always canonicalize `OUTPUT_DIR="$(cd "${OUTPUT_DIR}" && pwd)"` immediately after `mkdir -p`.
- **Stale `CMakeCache.txt` across host/container mounts or image upgrades:** Auto-detect path/library drift in `build_all.sh` and clean `build/px4_sitl_default` automatically.
- **Orphaned `--network=host` containers:** Killing a host wrapper (`docker run`) does not always kill the container process immediately, leaving TCP port 4560 bound. Always clean up stale containers if a run is aborted mid-flight.
- **ULog path inside PX4 POSIX rootfs:** PX4 writes logs to `${ROOTFS_DIR}/fs/log/...`, not `${ROOTFS_DIR}/log/...`. Use `find "${ROOTFS_DIR}" -name '*.ulg'`.

### Failure 12 (Breakthrough): Cross-ISA (x86_64 ↔ ARM64) Floating-Point & `libm` Drift
- **Symptom:** Running the identical 120-run Monte Carlo campaign on x86_64 and ARM64 (`helios`) gave `120/120` identical configs and `r = 0.998–0.999999` ensemble correlation, yet **`0/120` SHA-256 matches**! Forensic diff of `run_001` showed:
  1. `sensor_baro.pressure` was bit-identical through `t = 9.94 s`, proving our PRNG and atmosphere math matched.
  2. In JSBSim (`state_trace.csv`), `118/120` runs first diverged on the ground by **`6.78e-19 rad/s`** (1 ULP of `double`) from ISA-specific `glibc` `libm` polynomials (`sin`/`cos`/`atan2`/`exp`/`log`).
  3. In PX4 EKF2 (`vehicle_local_position.z`), the very first sample (`t = 308000 us`) differed by **`3.18e-11 m`** because `cmake/px4_add_common_flags.cmake` enabled `-freciprocal-math` AND ARM64 GCC defaulted to `-ffp-contract=fast` (emitting hardware FMA `fmadd`/`fmsub` with single rounding where x86_64 `-O2` used separate multiply+add with double rounding).
  4. On `34/120` runs, that tiny EKF2 drift shifted a discrete takeoff threshold by `±8–116 ms`, amplifying into `1–2 m` same-timestamp trajectory differences even when landing points were only `2 mm` apart.
- **Fix (Achieved 100% Native Cross-ISA Bit-Exactness):**
  1. Added `-ffp-contract=off -fno-reciprocal-math -fno-fast-math -fno-builtin-sincos` to POSIX SITL (`platforms/posix/cmake/px4_impl_os.cmake`), JSBSim (`Dockerfile`), and the bridge (`bridge/CMakeLists.txt`).
  2. Built `/usr/local/lib/libcoremath_override.so` from pinned **INRIA `CORE-MATH`** (`e2e6db2d8dcb`), exporting all **48 correctly-rounded (`0.5 ULP`)** `binary64`/`binary32` transcendentals (`sin`, `cos`, `sincos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `exp`, `exp2`, `expm1`, `log`, `log2`, `log10`, `log1p`, `pow`, `hypot`, `cbrt`, `sinh`, `cosh`, `tanh`, `asinh`, `acosh`, `atanh`).
  3. Linked `libcoremath_override.so` ahead of `-lm` into `libJSBSim.so`, `jsbsim_px4_bridge`, and `px4` (plus `LD_PRELOAD` in `run_sim.sh` so `libstdc++` calls match too).
- **Result:** Exact SHA-256 identity between x86_64 and ARM64 across a full 63.56-second, 15,884-step autonomous 100 m mission (`1f6557f6...` / `52835bae...`) at native speed.

### Failure 13 (Breakthrough): The Last Untracked Thread (`work_hrtthread` in `hrt_thread.c`) Causing `5` vs `6` Bootstrap Tick Flips
- **Symptom:** On `1/120` parallel Monte Carlo runs (`run_052` on x86_64, `run_086` on ARM64) and under `stress-ng --cpu 4` on ARM64, `sensor_combined.timestamp[0]` flipped from `24000 us` (`6` bootstrap ticks) to `20000 us` (`5` bootstrap ticks), shifting the entire simulation clock by `4 ms`.
- **Root Cause:** `work_hrtthread` (`platforms/common/work_queue/hrt_thread.c`, the background thread that runs all `hrt_tim_isr` / `ScheduleDelayed()` / `ScheduleOnInterval()` callbacks) was still sleeping with untracked `px4_usleep(next)`! At `t = 12000 us`, `Sensors::ScheduleDelayed(10_ms)` raced against `SimulatorMavlink::update_sensors(12000)`, instantiating `VehicleIMU` 1 tick earlier whenever `work_hrtthread` won the CPU race.
- **Fix:** Added `px4_lockstep_hrt_usleep_tracked(step_us)` (`step_us = min(next, 4000)`) in `hrt_thread.c` + `drv_hrt.cpp` so `work_hrtthread` is tracked in `LockstepComponents` from `t = 0` onward and completes every due HRT callout synchronously before `update_sensors()` on every single tick. Bootstrap now locks to **5 ticks (`20000 us`)** deterministically even under 4-core `stress-ng` on ARM64.

---

## 4. Common AI Pitfalls When Building Deterministic SITL

If you hand a deterministic SITL task to another AI agent on this tech stack, watch out for these high-frequency failure patterns:

1. **Equating "lockstep TCP enabled" with "bit-exact determinism":**
   Stock PX4 lockstep only paces the clock. AIs routinely assume `HIL_SENSOR` + `HIL_ACTUATOR_CONTROLS` is already deterministic and never test under `stress-ng --cpu 4` or compare raw SHA-256 hashes across runs. **Always mandate a 4-way automated test:** (1) 3× repeatability SHA-256, (2) viewer UDP on/off SHA-256, (3) seed sensitivity, (4) `stress-ng` CPU load SHA-256.
2. **Trusting coarse mission metrics without inspecting actuator/inner-loop plots:**
   Failure 9 (zero yaw torque -> 2 motors at `8200 RPM`, 2 motors at `0 RPM`) passed every high-level test (`success=1`, `landing_err=0.22 m`, `peak_agl=15.7 m`). Only visually inspecting the per-motor RPM and attitude time-series caught it. **Always inspect per-motor RPMs, roll/pitch/yaw tracking, and electrical power on a real multi-axis maneuver (takeoff + yaw turn + cruise + land) before running a Monte Carlo sweep.**
3. **Thinking hardware CPU throttling / single-core pinning fixes concurrency or FP drift:**
   Throttling CPU frequency or pinning to 1 core *never* fixes cross-ISA FMA/`libm` differences, *never* eliminates OS preemption on wall-clock sleeps, and *worsens* async `Logger` sample starvation. Determinism must come from logical synchronization barriers + strict IEEE-754 math, never wall-clock tuning.
4. **Overlooking `work_hrtthread` and `Logger` as untracked background threads:**
   Tracking `WorkQueue:INS0`, `Commander`, and `Navigator` is not enough: `hrt_thread.c` drives every `ScheduleDelayed()` timer in PX4, and `Logger` runs its own polling loop. Both must be deterministically synchronized with `SimulatorMavlink` (with a startup ready barrier for `Logger` and clean condvar teardown before `exit(0)`).
5. **Assuming `-ffp-contract=off` on JSBSim alone gives cross-ISA parity:**
   PX4 itself compiles with `-freciprocal-math` (`cmake/px4_add_common_flags.cmake`) and ARM64 GCC defaults to `-ffp-contract=fast`, AND glibc `libm` differs by 1 ULP between x86_64 and aarch64. All three binaries (`libJSBSim`, bridge, and `px4`) need strict IEEE-754 flags + a correctly-rounded `libm` (`CORE-MATH`) + `LD_PRELOAD` for `libstdc++`.
6. **Guessing JSBSim XML conventions instead of reading installed headers:**
   JSBSim XML has sharp edges (`<latitude>` is geocentric, `<moment>` uses `magnitude-lbsft`, structural X points aft while BODY FRD X points forward, `FGFDMExec::LoadModel` takes `SGPath` or model name depending on version). **Always verify against `/usr/local/include/JSBSim/` headers and print `t = 0` geodetic state + single-axis impulse responses.**
7. **Sending mission/mode commands over UDP instead of in-band TCP:**
   AIs reach for `pymavlink` over UDP 14540/14580 because that's what standard PX4 tutorials show. That guarantees non-deterministic arrival ticks. Keep UDP `pymavlink` *strictly* for one-time offline `dataman` generation (`build_mission_dataman.py`), and send all runtime commands in-band over TCP lockstep (`target_system = 0` so multi-instance `px4 -i N` works).
8. **Ignoring POSIX `dash` vs `bash` in `ROMFS` startup scripts:**
   PX4 `rcS` executes under `/bin/sh` (`dash` on Ubuntu). Bashisms (`[[ ]]`, arrays) and non-POSIX utilities (`usleep`) silently fail in containers.

---

## 5. Reusable Blueprint / Prompt for Another AI Agent

You can hand the specification below to another AI agent to implement or extend cross-ISA bit-exact deterministic SITL on the same PX4 + JSBSim + FlightGear + Docker stack:

> ### Specification: Cross-ISA Bit-Exact Deterministic PX4 + JSBSim + FlightGear SITL
> 1. **Containerized Toolchain (Ubuntu 22.04, x86_64 & arm64):**
>    - Build `/usr/local/lib/libcoremath_override.so` from pinned **INRIA `CORE-MATH`** exporting all 48 `binary64`/`binary32` transcendentals (`sin`, `cos`, `sincos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `exp`, `exp2`, `expm1`, `log`, `log2`, `log10`, `log1p`, `pow`, `hypot`, `cbrt`, `sinh`, `cosh`, `tanh`, `asinh`, `acosh`, `atanh`) with a version script hiding internal symbols.
>    - Build pinned `JSBSim` (`v1.2.1`) from source with `-O2 -fno-fast-math -ffp-contract=off -fno-reciprocal-math -fno-builtin-sincos` linked against `-Wl,--no-as-needed -lcoremath_override`.
>    - Install PX4 SITL build dependencies, FlightGear, `nlohmann-json3-dev`, `stress-ng`, `pyulog`, `pymavlink`, `matplotlib`, `pandas`.
>    - Mount the single unified repo root into the container; never rely on hardcoded sibling paths or host-installed libraries.
> 2. **Authoritative C++17 Bridge:**
>    - Compile with `-O2 -fno-fast-math -ffp-contract=off -fno-reciprocal-math -fno-builtin-sincos` and link `libcoremath_override.so` (and set `LD_PRELOAD=/usr/local/lib/libcoremath_override.so` in the runner so `libstdc++` uses `CORE-MATH` too).
>    - Integer microsecond simulation clock (`t_us = step * dt_us`, e.g. `4000 us` = 250 Hz, with `4×` JSBSim substeps = 1 kHz physics).
>    - Deterministic per-channel PRNG (SplitMix64 key derivation + `std::mt19937_64`) for IMU, baro, mag, and Gauss-Markov GNSS. Include period-4 `(+1,+1,-1,-1)` ±1 LSB IMU dither when `--noise off` so PX4's `DataValidator` never trips under trapezoidal integration.
>    - Send all runtime scenario commands (`ARM`, `SET_MODE`, `TAKEOFF`, `LAND`) **in-band** as `MAVLINK_MSG_ID_COMMAND_LONG` (`target_system = 0`) over the private TCP lockstep socket (`4560 + instance`).
>    - Stream FlightGear `FGNetFDM` v24 big-endian packets over non-blocking UDP (`MSG_DONTWAIT`) and record `.fgfdm` binary traces for offline replay (`fg_replay`). FlightGear must always run with `--fdm=null`.
> 3. **Opt-In PX4 Core Guard (`PX4_SIM_DETERMINISTIC=1`):**
>    - In `platforms/posix/cmake/px4_impl_os.cmake` + `platforms/posix/CMakeLists.txt`: add `-ffp-contract=off -fno-reciprocal-math -fno-fast-math -fno-builtin-sincos` for POSIX SITL and link `libcoremath_override.so` ahead of `-lm` when present.
>    - Virtualize `CLOCK_REALTIME` from `PX4_SIM_UTC_EPOCH_US + hrt_absolute_time()`.
>    - Funnel all `WorkQueueManager` WorkItems onto a single FIFO WorkQueue (`INS0`) with a mutex+condvar quiescence barrier (`workqueue_busy/idle/wait_for_workqueues`).
>    - Track `work_hrtthread` (`platforms/common/work_queue/hrt_thread.c`) via `px4_lockstep_hrt_usleep_tracked()` so all HRT callouts execute synchronously before `update_sensors()`.
>    - Replace `Commander` and `Navigator` sleeps with tracked lockstep sleeps at phase-disjoint cadences (`Commander` 10 ms / 3 ticks; `Navigator` 4 ms then 24 ms -> `k ≡ 1 mod 3`).
>    - Add a synchronous 1:1 `Logger` step handshake (`logger_wait`/`logger_step`/`wait_for_logger_ready`/`logger_unregister`): `SimulatorMavlink` waits for `Logger` ready before sending `HEARTBEAT`, steps `Logger` after workqueues quiesce on every tick, and calls `logger_unregister()` after `SIGINT` before `exit(0)` destroys static condvars.
>    - In `SimulatorMavlink`: publish mag/baro before accel/gyro, wait for workqueue quiescence, decode in-band `COMMAND_LONG`, and flush+exit cleanly on TCP EOF.
>    - In `Logger`: immediate topic subscription (`try_to_subscribe`), `min_write_chunk = 1` + pending-bytes drain on exit.
>    - In `MavlinkMissionManager`: clamp `mission.timestamp` from `0` to `1` when `hrt_absolute_time() == 0`.
>    - In `rcS`: defer `. px4-rc.simulator` until after modules initialize at `t = 0` (POSIX `dash` compatible), disable `load_mon`/`tone_alarm`, use single-IMU synchronous `ekf2`.
> 4. **JSBSim Airframe Verification Checklist (Mandatory Before Monte Carlo):**
>    - Verify `t = 0` geodetic lat/lon/alt (JSBSim `<latitude>` is geocentric!).
>    - Verify `<moment>` uses `external_reactions/{name}/magnitude-lbsft` (NOT `/magnitude`).
>    - Verify structural-to-FRD sign conventions on all 4 rotors (+roll, +pitch, +yaw impulse tests) and plot per-motor RPMs + roll/pitch/yaw on a full mission with a heading turn.
> 5. **Mandatory Verification Gate:**
>    - Run `bridge_unit_tests` and verify exact cross-ISA math digest (`0xd1accd2b66d969fd`).
>    - Run automated determinism test proving byte-exact SHA-256 equality on `state_trace.csv`, `fg_trace.fgfdm`, and all ULog topics across: (a) 3× repeat runs, (b) FlightGear UDP on vs off, (c) `--instance 0` vs `--instance 1`, (d) 4-core `stress-ng` contention, (e) x86_64 vs ARM64 hosts, plus seed-sensitivity check.
