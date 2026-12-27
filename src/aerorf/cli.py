"""CLI for AeroRF-Swarm v3: physics, vitals, uwb-cal, train-baseline, mission, record-demo, replay, simulate, serve."""
import argparse
import json
import math
from pathlib import Path
import time

from .dsp import estimate_vitals, synthesize_csi_phase_series
from .hologram import write_hologram_html
from .locator import plan_perch_ring, simulate_bistatic_ranges, solve_target_3d
from .mission import export_px4_mission_json, generate_mission_timeline
from .physics import compute_rf_physics
from .pose_model import synthesize_paired_dataset, train_and_evaluate_ridge
from .receiver import CsiUdpServer, decode_csi_packet, encode_csi_packet, send_mock_burst
from .recorder import SessionRecorder, replay_session
from .server import serve_live
from .tracker import MultiTargetTracker
from .uwb import calibrate_uwb_anchors, evaluate_calibration_error, simulate_uwb_ranges


def main(argv=None):
    parser = argparse.ArgumentParser(description="AeroRF-Swarm v3 — SAR multistatic RF drone swarm platform.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_phys = sub.add_parser("physics", help="Compare Wi-Fi CSI vs mmWave link budgets & wall attenuation.")
    p_phys.add_argument("--vibration-mm", type=float, default=15.0)
    p_phys.add_argument("--wall", default="drywall")

    p_vit = sub.add_parser("vitals", help="Run breathing & heart-rate Goertzel DSP.")
    p_vit.add_argument("--breath-bpm", type=float, default=16.0)
    p_vit.add_argument("--heart-bpm", type=float, default=72.0)

    p_uwb = sub.add_parser("uwb-cal", help="Run GPS-denied UWB inter-drone anchor self-calibration test.")
    p_uwb.add_argument("--drones", type=int, default=6)
    p_uwb.add_argument("--noise-m", type=float, default=0.04)

    p_pose = sub.add_parser("train-baseline", help="Train & evaluate synthetic CSI->17-joint ridge baseline.")
    p_pose.add_argument("--samples", type=int, default=240)

    p_mis = sub.add_parser("mission", help="Export PX4/MAVSDK WGS84 perch-ring mission JSON.")
    p_mis.add_argument("--drones", type=int, default=6)
    p_mis.add_argument("--lat", type=float, default=33.6844)
    p_mis.add_argument("--lon", type=float, default=73.0479)
    p_mis.add_argument("--out", type=Path, default=Path("build/px4_mission.json"))

    p_udp = sub.add_parser("udp-test", help="Verify ESP32-S3 UDP CSI protocol over localhost loopback.")
    p_udp.add_argument("--count", type=int, default=6)

    p_rec = sub.add_parser("record-demo", help="Record a mock CSI JSONL capture session.")
    p_rec.add_argument("--out", type=Path, default=Path("sessions/demo_capture.jsonl"))
    p_rec.add_argument("--count", type=int, default=24)

    p_rep = sub.add_parser("replay", help="Replay & validate a recorded JSONL capture session.")
    p_rep.add_argument("session_path", type=Path)

    p_sim = sub.add_parser("simulate", help="Run full v3 multi-target + NLOS outlier simulation & export hologram.html.")
    p_sim.add_argument("--drones", type=int, default=6)
    p_sim.add_argument("--noise-m", type=float, default=0.08)
    p_sim.add_argument("--outlier-prob", type=float, default=0.15)
    p_sim.add_argument("--wall", default="drywall")
    p_sim.add_argument("--out", type=Path, default=Path("build/hologram.html"))

    p_srv = sub.add_parser("serve", help="Serve live SSE mission control dashboard.")
    p_srv.add_argument("--dir", type=Path, default=Path("build"))
    p_srv.add_argument("--port", type=int, default=8090)

    args = parser.parse_args(argv)

    if args.cmd == "physics":
        wifi = compute_rf_physics(5.2, 80.0, 12.0, args.vibration_mm, args.wall)
        mmw = compute_rf_physics(60.0, 4000.0, 12.0, args.vibration_mm, args.wall)
        print(json.dumps({"wifi_5_2ghz_80mhz": wifi, "mmwave_60ghz_4ghz": mmw}, indent=2))
        return 0

    if args.cmd == "vitals":
        _, phases = synthesize_csi_phase_series(breath_bpm=args.breath_bpm, heart_bpm=args.heart_bpm)
        res = estimate_vitals(phases, fs_hz=20.0)
        print(json.dumps({k: v for k, v in res.items() if not k.startswith("spectrum_")}, indent=2))
        return 0

    if args.cmd == "uwb-cal":
        drones = plan_perch_ring(num_drones=args.drones, radius_m=8.0)
        true_pos = [d["pos"] for d in drones]
        edges = simulate_uwb_ranges(true_pos, noise_std_m=args.noise_m, seed=19)
        cal = calibrate_uwb_anchors(args.drones, edges, [p[2] for p in true_pos], init_xy=[[p[0] + 0.3, p[1] - 0.3] for p in true_pos])
        err_cm = evaluate_calibration_error(true_pos, cal["calibrated_positions"]) * 100.0
        cal["mean_anchor_error_cm"] = round(err_cm, 2)
        print(json.dumps(cal, indent=2))
        return 0

    if args.cmd == "train-baseline":
        X, Y = synthesize_paired_dataset(num_samples=args.samples)
        print(json.dumps(train_and_evaluate_ridge(X, Y), indent=2))
        return 0

    if args.cmd == "mission":
        drones = plan_perch_ring(num_drones=args.drones, radius_m=8.0)
        plan = export_px4_mission_json(drones, launch_lat=args.lat, launch_lon=args.lon)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
        print(f"Exported PX4 mission plan for {args.drones} drones to {args.out}")
        return 0

    if args.cmd == "udp-test":
        srv = CsiUdpServer(host="127.0.0.1", port=0).start()
        try:
            send_mock_burst("127.0.0.1", srv.port, node_id="D1", count=args.count)
            deadline = time.time() + 2.0
            while len(srv.packets) < args.count and time.time() < deadline:
                time.sleep(0.05)
            print(json.dumps({"received": len(srv.packets), "errors": srv.errors}, indent=2))
        finally:
            srv.stop()
        return 0

    if args.cmd == "record-demo":
        with SessionRecorder(args.out, metadata={"schema": "aerorf_csi_v1", "mode": "synthetic"}) as rec:
            for i in range(args.count):
                raw = encode_csi_packet(f"D{(i % 6) + 1}", int(time.time() * 1e6), 36, -54, [((i + k) % 16) - 8 for k in range(16)])
                rec.write_packet(decode_csi_packet(raw))
        print(f"Recorded {args.count} packets to {args.out}")
        return 0

    if args.cmd == "replay":
        meta, pkts = replay_session(args.session_path)
        nodes = sorted({p["node_id"] for p in pkts})
        print(json.dumps({"metadata": meta, "packets": len(pkts), "nodes": nodes}, indent=2))
        return 0

    if args.cmd == "simulate":
        wifi = compute_rf_physics(5.2, 80.0, 12.0, 15.0, args.wall)
        mmw = compute_rf_physics(60.0, 4000.0, 12.0, 15.0, args.wall)
        drones = plan_perch_ring(num_drones=args.drones, radius_m=8.0)
        true_pos = [d["pos"] for d in drones]
        edges = simulate_uwb_ranges(true_pos, noise_std_m=0.04, seed=19)
        uwb = calibrate_uwb_anchors(args.drones, edges, [p[2] for p in true_pos], init_xy=[[p[0] + 0.3, p[1] - 0.3] for p in true_pos])
        uwb["mean_anchor_error_cm"] = round(evaluate_calibration_error(true_pos, uwb["calibrated_positions"]) * 100.0, 2)

        frames = generate_mission_timeline(drones)
        tracker = MultiTargetTracker()
        specs = [
            ("Subject-1", "standing", [1.65, -1.10, 1.05], [0.06, 0.04, 0.0], 16),
            ("Subject-2", "crouched", [-1.75, 1.25, 0.65], [0.0, 0.0, 0.0], 20),
        ]
        latest_solves = {}
        for step in range(10):
            dets = []
            for idx, (name, pose, base, vel, bpm) in enumerate(specs):
                truth = [base[k] + vel[k] * step for k in range(3)]
                meas = simulate_bistatic_ranges(drones, truth, noise_std_m=args.noise_m, outlier_prob=args.outlier_prob, seed=7 + step * 13 + idx)
                s = solve_target_3d(drones, meas)
                dets.append(s["estimated_xyz"])
                latest_solves[name] = (truth, s)
            tracks = tracker.step(dets, dt=0.2)

        targets = []
        for idx, (name, pose, _, _, bpm) in enumerate(specs):
            truth, s = latest_solves[name]
            tr = tracks[idx]
            err_m = math.sqrt(sum((a - b) ** 2 for a, b in zip(truth, tr["pos"])))
            targets.append({
                "name": name, "pose": pose, "true_xyz": [round(v, 3) for v in truth],
                "solve": dict(s, estimated_xyz=tr["pos"]), "error_m": round(err_m, 4),
                "bpm_breath": bpm, "trail": tr["trail"],
            })

        _, phases = synthesize_csi_phase_series(breath_bpm=16.0, heart_bpm=72.0)
        vitals = estimate_vitals(phases, fs_hz=20.0)
        X, Y = synthesize_paired_dataset(num_samples=200)
        pose_metrics = train_and_evaluate_ridge(X, Y)
        html_p = write_hologram_html(args.out, drones, targets, wifi, mmw, frames, vitals, pose_metrics, uwb)
        print(json.dumps({
            "targets": [{k: v for k, v in t.items() if k != "trail"} for t in targets],
            "uwb_calibration": {k: v for k, v in uwb.items() if k != "calibrated_positions"},
            "wifi_link_budget": wifi["link_budget"],
            "pose_baseline": pose_metrics,
            "html": str(html_p),
        }, indent=2))
        return 0

    if args.cmd == "serve":
        httpd = serve_live(args.dir, port=args.port, demo_mode=True)
        print(f"Live SSE Mission Control at http://127.0.0.1:{args.port}/hologram.html  (Ctrl+C to stop)")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
