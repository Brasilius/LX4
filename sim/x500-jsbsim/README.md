# LX4 — Deterministic Holybro X500 V2 JSBSim + PX4 SITL

Bit-exact deterministic PX4 SITL simulation of the **Holybro X500 V2** quadrotor over **JSBSim** (`v1.2.1`) with **FlightGear** purely as a decoupled passive visual viewer (`--fdm=null`), packaged in a portable **Ubuntu 22.04 Docker container**.

For the complete engineering post-mortem, failure catalog, and AI implementation blueprint, see [docs/DETERMINISTIC_SITL_MEMO.md](docs/DETERMINISTIC_SITL_MEMO.md).

---

## Architecture

- **Authoritative Physics & Integer Clock (`bridge/`):** C++17 bridge linking `libJSBSim` (`FGFDMExec`, compiled with `-O2 -fno-fast-math -ffp-contract=off -fno-reciprocal-math -fno-builtin-sincos` + pinned INRIA `CORE-MATH` `libcoremath_override.so`) using an integer microsecond clock (`t_us = step * 4000`, `250 Hz` `HIL_SENSOR`, `1000 Hz` JSBSim substeps), per-channel SplitMix64 + `std::mt19937_64` seeded sensor noise, and strict 1-to-1 MAVLink TCP lockstep against PX4 `simulator_mavlink`.
- **Opt-in PX4 Deterministic Mode (`PX4_SIM_DETERMINISTIC=1`):** Minimal, opt-in changes in LX4 (`PX4-Autopilot`) adding strict IEEE-754 FP + `CORE-MATH` linkage, virtualized `CLOCK_REALTIME`, single FIFO workqueue quiescence barrier, tracked `work_hrtthread`, phase-disjoint tracked Commander/Navigator lockstep sleeps, synchronous 1:1 Logger handshake, startup mission timestamp guard, and the `3012_jsbsim_x500` airframe. Verified **100% bit-exact across x86_64 and ARM64 hosts**. Default PX4 behavior is unchanged when `PX4_SIM_DETERMINISTIC` is unset.
- **Decoupled FlightGear Viewer (`models/holybro_x500/`):** Receives non-blocking big-endian `FGNetFDM` v24 UDP packets (`MSG_DONTWAIT`) and/or replays recorded `.fgfdm` traces via `fg_replay`. Viewer frame rate or headless mode has zero feedback into JSBSim or PX4.

---

## Quick Start (Any Machine with Docker or Podman)

```bash
# 1. Clone LX4 with submodules
git clone --recursive https://github.com/Brasilius/LX4.git
cd LX4

# 2. One-command setup: build the Ubuntu 22.04 SITL image, compile PX4 SITL + JSBSim bridge, and run unit tests
./sim/x500-jsbsim/scripts/dev_container.sh setup

# 3. Verify bit-exact determinism (repeatability, FG UDP invariance, seed sensitivity, CPU stress invariance)
./sim/x500-jsbsim/scripts/dev_container.sh exec -- \
  python3 verification/verify_determinism.py --scenario scenarios/idle_ground_10s.json --runs 3 --seed 42 --with-stress

# 4. Run a single deterministic 40 s hover flight (headless or with FlightGear GUI)
./sim/x500-jsbsim/scripts/dev_container.sh exec -- \
  ./scripts/run_sim.sh --scenario scenarios/hover_30s.json --seed 42 --output-dir out/hover_42 --headless

./sim/x500-jsbsim/scripts/dev_container.sh exec --gui -- \
  ./scripts/run_sim.sh --scenario scenarios/hover_30s.json --seed 42 --output-dir out/hover_42_gui --gui

# 5. Replay any headless run visually in FlightGear
./sim/x500-jsbsim/scripts/dev_container.sh exec --gui -- \
  ./build/fg_replay --input out/hover_42/fg_trace.fgfdm --host 127.0.0.1 --port 5550

# 6. Reproduce the 120-run Lucerne Dry Lake 100 m Monte Carlo campaign (~2.5 min on 6 workers)
./sim/x500-jsbsim/scripts/dev_container.sh exec -- \
  python3 scripts/run_lucerne_mc.py --runs 120 --mc-seed 2026 --workers 6 --out-dir out/lucerne_mc_120
```

## Archived Verification Results

- [results/lucerne_mc_120/README.md](results/lucerne_mc_120/README.md) — 120/120 deterministic flights at Lucerne Dry Lake, CA (`CEP50 = 0.394 m`, `CEP95 = 0.929 m`, overview plots + `summary.csv`)
- [docs/DETERMINISTIC_SITL_MEMO.md](docs/DETERMINISTIC_SITL_MEMO.md) — Engineering memo, exact failure modes & fixes, and AI playbook for replicating deterministic PX4 + JSBSim SITL
