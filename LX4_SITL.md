# LX4 — Portable Deterministic PX4 + JSBSim SITL (Holybro X500 V2)

**LX4** is a fork of `PX4/PX4-Autopilot` adding opt-in **cross-ISA (x86_64 ↔ ARM64) bit-exact deterministic SITL** (`PX4_SIM_DETERMINISTIC=1`, strict IEEE-754 FP + INRIA `CORE-MATH` `libm` override + tracked HRT/WorkQueue/Logger lockstep) paired with a self-contained **Holybro X500 V2 JSBSim + FlightGear** simulation suite in [`sim/x500-jsbsim/`](sim/x500-jsbsim/).

## Rebuild & Run on Any Machine

Requirements: `git` and `docker` (or `podman`). No host CMake, JSBSim, FlightGear, or PX4 toolchain installation is needed.

```bash
git clone --recursive https://github.com/Brasilius/LX4.git
cd LX4

# Build Ubuntu 22.04 container image + compile PX4 SITL + JSBSim bridge + run unit tests
./sim/x500-jsbsim/scripts/dev_container.sh setup

# Run automated bit-exact determinism verification (CSV + FGNetFDM + ULog)
./sim/x500-jsbsim/scripts/dev_container.sh exec -- \
  python3 verification/verify_determinism.py --scenario scenarios/idle_ground_10s.json --runs 3 --seed 42 --with-stress

# Run the 120-flight Lucerne Dry Lake 100 m Monte Carlo campaign
./sim/x500-jsbsim/scripts/dev_container.sh exec -- \
  python3 scripts/run_lucerne_mc.py --runs 120 --mc-seed 2026 --workers 6 --out-dir out/lucerne_mc_120
```

## Key Documentation & Artifacts

- **Simulation Suite Guide:** [sim/x500-jsbsim/README.md](sim/x500-jsbsim/README.md)
- **Engineering Memo & AI Implementation Playbook:** [sim/x500-jsbsim/docs/DETERMINISTIC_SITL_MEMO.md](sim/x500-jsbsim/docs/DETERMINISTIC_SITL_MEMO.md)
- **Lucerne Dry Lake 120-Run Monte Carlo Summary:** [sim/x500-jsbsim/results/lucerne_mc_120/README.md](sim/x500-jsbsim/results/lucerne_mc_120/README.md)
