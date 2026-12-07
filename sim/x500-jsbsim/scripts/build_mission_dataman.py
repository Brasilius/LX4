#!/usr/bin/env python3
"""Upload a QGC .plan mission to PX4 SITL once and snapshot fs/dataman for deterministic MC runs."""

import argparse
import json
import os
import shutil
import signal
import subprocess
import tempfile
import time
from pathlib import Path

from pymavlink import mavutil


def main() -> int:
    parser = argparse.ArgumentParser(description="Build canonical PX4 dataman from a QGC .plan file")
    parser.add_argument("--plan", default="missions/lucerne_100m_land.plan")
    parser.add_argument("--out", default="missions/lucerne_100m_land.dataman")
    parser.add_argument("--init", default="init_lucerne.xml")
    args = parser.parse_args()

    repo_dir = Path(__file__).resolve().parent.parent
    px4_build = Path(os.environ.get("PX4_DIR", str(repo_dir.parent.parent))) / "build" / "px4_sitl_default"
    bridge_bin = repo_dir / "build" / "jsbsim_px4_bridge"

    plan_path = (repo_dir / args.plan).resolve()
    out_path = (repo_dir / args.out).resolve()
    plan = json.loads(plan_path.read_text())
    items = plan["mission"]["items"]
    print(f"[dataman] Loaded {len(items)} mission items from {plan_path.name}")

    rootfs = Path(tempfile.mkdtemp(prefix="x500_dataman_build_"))
    bridge_proc = None
    px4_proc = None
    try:
        bridge_proc = subprocess.Popen(
            [
                str(bridge_bin),
                "--model-dir", str(repo_dir / "models"),
                "--aircraft", "holybro_x500",
                "--init", args.init,
                "--duration", "60.0",
                "--seed", "1",
                "--no-fg-udp",
                "--tcp-port", "4560",
                "--mag-ned", "0.233,0.047,0.405",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(0.3)

        env = os.environ.copy()
        env["PX4_SIM_DETERMINISTIC"] = "1"
        env["PX4_SIM_MODEL"] = "jsbsim_x500"
        env["PX4_ROS2_MIDDLEWARE"] = "none"
        px4_proc = subprocess.Popen(
            [str(px4_build / "bin" / "px4"), "-i", "0", "-d", str(px4_build / "etc")],
            cwd=str(rootfs),
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        # Connect to PX4 onboard MAVLink UDP (PX4 sends to 14540, listens on 14580)
        mav = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
        hb = mav.wait_heartbeat(timeout=20)
        if hb is None:
            raise RuntimeError("Timed out waiting for PX4 heartbeat on UDP 14540")
        print(f"[dataman] Connected to PX4 sysid={mav.target_system} compid={mav.target_component}")

        # Upload mission using MAVLink Mission Protocol (MISSION_ITEM_INT)
        mav.mav.mission_count_send(
            mav.target_system,
            mav.target_component,
            len(items),
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
        )

        uploaded = 0
        deadline = time.time() + 15.0
        while time.time() < deadline:
            msg = mav.recv_match(
                type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                blocking=True,
                timeout=2.0,
            )
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                seq = int(msg.seq)
                it = items[seq]
                p = it["params"]
                p1 = float(p[0] or 0.0)
                p2 = float(p[1] or 0.0)
                p3 = float(p[2] or 0.0)
                p4 = float("nan") if p[3] is None else float(p[3])
                lat_e7 = int(round(float(p[4]) * 1e7))
                lon_e7 = int(round(float(p[5]) * 1e7))
                alt = float(p[6])
                mav.mav.mission_item_int_send(
                    mav.target_system,
                    mav.target_component,
                    seq,
                    int(it["frame"]),
                    int(it["command"]),
                    1 if seq == 0 else 0,
                    1 if it.get("autoContinue", True) else 0,
                    p1, p2, p3, p4,
                    lat_e7, lon_e7, alt,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
                uploaded += 1
                print(f"[dataman] Sent WP {seq}: cmd={it['command']} lat={lat_e7/1e7:.7f} lon={lon_e7/1e7:.7f} alt={alt}")
            elif mtype == "MISSION_ACK":
                if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"Mission rejected by PX4: ack={msg.type}")
                print(f"[dataman] PX4 accepted mission ({uploaded} items)!")
                break
        else:
            raise RuntimeError("Timed out waiting for MISSION_ACK from PX4")

        # Give dataman a moment to flush to disk before closing
        time.sleep(0.5)
        bridge_proc.terminate()
        bridge_proc.wait(timeout=5)
        time.sleep(0.5)
        if px4_proc.poll() is None:
            px4_proc.send_signal(signal.SIGINT)
            try:
                px4_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                px4_proc.kill()

        src_dataman = rootfs / "fs" / "dataman"
        if not src_dataman.exists():
            raise FileNotFoundError(f"Expected dataman at {src_dataman}")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src_dataman, out_path)
        print(f"[dataman] Saved canonical mission dataman ({out_path.stat().st_size} bytes) -> {out_path}")
        return 0
    finally:
        if bridge_proc and bridge_proc.poll() is None:
            bridge_proc.kill()
        if px4_proc and px4_proc.poll() is None:
            px4_proc.kill()
        shutil.rmtree(rootfs, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
