#!/usr/bin/env python3
"""Automated bit-exact determinism verification suite for Holybro X500 JSBSim + PX4 SITL."""

import argparse
import hashlib
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from pyulog import ULog


KEY_TOPICS = [
    "sensor_combined",
    "vehicle_attitude",
    "vehicle_angular_velocity",
    "vehicle_local_position",
    "vehicle_local_position_groundtruth",
    "actuator_outputs",
]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def compare_ulogs(path_a: Path, path_b: Path) -> tuple[bool, list[str]]:
    """Compare every sample in KEY_TOPICS bit-for-bit between two ULog files."""
    if not path_a.exists() or not path_b.exists():
        return False, [f"Missing ULog: {path_a.exists()} vs {path_b.exists()}"]

    u_a = ULog(str(path_a))
    u_b = ULog(str(path_b))
    diffs: list[str] = []

    map_a = {(d.name, d.multi_id): d.data for d in u_a.data_list}
    map_b = {(d.name, d.multi_id): d.data for d in u_b.data_list}

    for topic in KEY_TOPICS:
        key = (topic, 0)
        if key not in map_a or key not in map_b:
            diffs.append(f"Topic {topic} missing (a={key in map_a}, b={key in map_b})")
            continue

        da = map_a[key]
        db = map_b[key]
        if set(da.keys()) != set(db.keys()):
            diffs.append(f"Topic {topic} field set mismatch")
            continue

        for field in sorted(da.keys()):
            arr_a = np.asarray(da[field])
            arr_b = np.asarray(db[field])
            if arr_a.shape != arr_b.shape:
                diffs.append(f"{topic}.{field}: shape {arr_a.shape} != {arr_b.shape}")
                continue
            if not np.array_equal(arr_a, arr_b, equal_nan=True):
                max_diff = float(np.nanmax(np.abs(arr_a.astype(np.float64) - arr_b.astype(np.float64))))
                first_idx = int(np.flatnonzero(arr_a != arr_b)[0])
                diffs.append(
                    f"{topic}.{field}: first mismatch at idx {first_idx} "
                    f"({arr_a[first_idx]} vs {arr_b[first_idx]}), max_abs_diff={max_diff:.3e}"
                )

    return len(diffs) == 0, diffs


def run_once(run_script: Path, scenario: Path, out_dir: Path, seed: int,
             noise: str, extra_args: list[str]) -> None:
    cmd = [
        str(run_script),
        "--scenario", str(scenario),
        "--output-dir", str(out_dir),
        "--seed", str(seed),
        "--noise", noise,
        *extra_args,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(
            f"Simulation failed (rc={res.returncode}):\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify bit-exact determinism of X500 JSBSim + PX4 SITL")
    parser.add_argument("--scenario", default="scenarios/idle_ground_10s.json")
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--pin-core", default="", help="Optional CPU core pin passed to run_sim.sh")
    parser.add_argument("--with-stress", action="store_true", help="Also test under stress-ng CPU load")
    args = parser.parse_args()

    repo_dir = Path(__file__).resolve().parent.parent
    run_script = repo_dir / "scripts" / "run_sim.sh"
    scenario = (repo_dir / args.scenario).resolve()
    extra = ["--pin-core", args.pin_core] if args.pin_core else []

    work_dir = Path(tempfile.mkdtemp(prefix="x500_det_verify_"))
    print(f"[verify] Work dir: {work_dir}")
    print(f"[verify] Scenario: {scenario.name}, runs={args.runs}, seed={args.seed}")

    all_ok = True
    try:
        # Test 1: Repeatability across N runs with identical seed
        print("\n=== Test 1: Bit-Exact Repeatability ===")
        base_dir = work_dir / "run_0"
        run_once(run_script, scenario, base_dir, args.seed, "on", ["--no-fg-udp", *extra])
        base_csv_hash = sha256_file(base_dir / "state_trace.csv")
        base_fg_hash = sha256_file(base_dir / "fg_trace.fgfdm")
        base_ulg_hash = sha256_file(base_dir / "flight.ulg") if (base_dir / "flight.ulg").exists() else "MISSING"
        print(f"  run_0: csv={base_csv_hash[:12]} fg={base_fg_hash[:12]} ulg={base_ulg_hash[:12]}")

        for i in range(1, args.runs):
            rdir = work_dir / f"run_{i}"
            run_once(run_script, scenario, rdir, args.seed, "on", ["--no-fg-udp", *extra])
            csv_hash = sha256_file(rdir / "state_trace.csv")
            fg_hash = sha256_file(rdir / "fg_trace.fgfdm")
            ulg_ok, ulg_diffs = compare_ulogs(base_dir / "flight.ulg", rdir / "flight.ulg")
            csv_ok = (csv_hash == base_csv_hash)
            fg_ok = (fg_hash == base_fg_hash)
            status = "PASS" if (csv_ok and fg_ok and ulg_ok) else "FAIL"
            print(f"  run_{i}: [{status}] csv_eq={csv_ok} fg_eq={fg_ok} ulg_topics_eq={ulg_ok}")
            if not (csv_ok and fg_ok and ulg_ok):
                all_ok = False
                for d in ulg_diffs[:10]:
                    print(f"    DIFF: {d}")

        # Test 2: Viewer Sink Invariance (--no-fg-udp vs UDP streaming enabled)
        print("\n=== Test 2: FlightGear UDP Sink Invariance ===")
        fg_udp_dir = work_dir / "run_fg_udp"
        run_once(run_script, scenario, fg_udp_dir, args.seed, "on", [*extra])
        csv_ok = sha256_file(fg_udp_dir / "state_trace.csv") == base_csv_hash
        ulg_ok, ulg_diffs = compare_ulogs(base_dir / "flight.ulg", fg_udp_dir / "flight.ulg")
        status = "PASS" if (csv_ok and ulg_ok) else "FAIL"
        print(f"  udp_on vs headless: [{status}] csv_eq={csv_ok} ulg_topics_eq={ulg_ok}")
        if not (csv_ok and ulg_ok):
            all_ok = False
            for d in ulg_diffs[:10]:
                print(f"    DIFF: {d}")

        # Test 3: Seed Sensitivity & Noise-Off Invariance
        print("\n=== Test 3: Seed Sensitivity & Noise-Off Invariance ===")
        diff_seed_dir = work_dir / "run_seed_alt"
        run_once(run_script, scenario, diff_seed_dir, args.seed + 1, "on", ["--no-fg-udp", *extra])
        noise_off_a = work_dir / "run_nonoise_a"
        noise_off_b = work_dir / "run_nonoise_b"
        run_once(run_script, scenario, noise_off_a, 1, "off", ["--no-fg-udp", *extra])
        run_once(run_script, scenario, noise_off_b, 9999, "off", ["--no-fg-udp", *extra])
        noff_csv_ok = sha256_file(noise_off_a / "state_trace.csv") == sha256_file(noise_off_b / "state_trace.csv")
        noff_ulg_ok, noff_diffs = compare_ulogs(noise_off_a / "flight.ulg", noise_off_b / "flight.ulg")
        diff_seed_changed, _ = compare_ulogs(base_dir / "flight.ulg", diff_seed_dir / "flight.ulg")
        seed_sens_ok = not diff_seed_changed
        print(f"  noise=on seed sensitivity: [{'PASS' if seed_sens_ok else 'FAIL'}] different_seed_changed_output={seed_sens_ok}")
        print(f"  noise=off seed invariance: [{'PASS' if (noff_csv_ok and noff_ulg_ok) else 'FAIL'}] "
              f"csv_eq={noff_csv_ok} ulg_eq={noff_ulg_ok}")
        if not (seed_sens_ok and noff_csv_ok and noff_ulg_ok):
            all_ok = False
            for d in noff_diffs[:10]:
                print(f"    DIFF: {d}")

        # Test 4: Optional CPU Load Invariance (stress-ng)
        if args.with_stress and shutil.which("stress-ng"):
            print("\n=== Test 4: Host CPU Load Invariance (stress-ng) ===")
            stress_proc = subprocess.Popen(
                ["stress-ng", "--cpu", "4", "--timeout", "120s"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            try:
                stress_dir = work_dir / "run_stress"
                run_once(run_script, scenario, stress_dir, args.seed, "on", ["--no-fg-udp", *extra])
                csv_ok = sha256_file(stress_dir / "state_trace.csv") == base_csv_hash
                ulg_ok, ulg_diffs = compare_ulogs(base_dir / "flight.ulg", stress_dir / "flight.ulg")
                print(f"  under stress-ng: [{'PASS' if (csv_ok and ulg_ok) else 'FAIL'}] "
                      f"csv_eq={csv_ok} ulg_topics_eq={ulg_ok}")
                if not (csv_ok and ulg_ok):
                    all_ok = False
                    for d in ulg_diffs[:10]:
                        print(f"    DIFF: {d}")
            finally:
                try:
                    import os, signal
                    os.killpg(stress_proc.pid, signal.SIGTERM)
                    stress_proc.wait(timeout=3)
                except Exception:
                    stress_proc.kill()
                    stress_proc.wait()

        print(f"\nOVERALL DETERMINISM VERIFICATION: {'PASS' if all_ok else 'FAIL'}")
        return 0 if all_ok else 1
    finally:
        if all_ok:
            shutil.rmtree(work_dir, ignore_errors=True)
        else:
            print(f"[verify] Preserving failure artifacts in: {work_dir}")


if __name__ == "__main__":
    sys.exit(main())
