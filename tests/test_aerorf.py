import json
import math
import py_compile
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from aerorf.dsp import estimate_vitals, synthesize_csi_phase_series
from aerorf.hologram import write_hologram_html
from aerorf.locator import plan_perch_ring, simulate_bistatic_ranges, solve_target_3d
from aerorf.mission import SwarmMissionController, export_px4_mission_json, generate_mission_timeline
from aerorf.physics import compute_link_budget, compute_rf_physics, estimate_wall_loss_db
from aerorf.pose_model import synthesize_paired_dataset, train_and_evaluate_ridge
from aerorf.receiver import CsiUdpServer, decode_csi_packet, encode_csi_packet, send_mock_burst
from aerorf.recorder import SessionRecorder, replay_session
from aerorf.server import serve_live
from aerorf.tracker import MultiTargetTracker
from aerorf.uwb import calibrate_uwb_anchors, evaluate_calibration_error, simulate_uwb_ranges


class AeroRfV3Tests(unittest.TestCase):
    def test_physics_walls_and_link_budget(self):
        wifi = compute_rf_physics(5.2, 80.0, 12.0, 15.0, "brick")
        mmw = compute_rf_physics(60.0, 4000.0, 12.0, 15.0, "brick")
        self.assertGreater(wifi["range_resolution_m"], 1.5)
        self.assertLess(mmw["range_resolution_m"], 0.05)
        self.assertFalse(wifi["phase_coherent_airborne"])
        lb_los = compute_link_budget(5.2, 80.0, 10.0, "free_space")
        lb_reb = compute_link_budget(5.2, 80.0, 10.0, "rebar_concrete")
        self.assertGreater(lb_los["snr_db"], lb_reb["snr_db"] + 30.0)
        self.assertGreater(estimate_wall_loss_db("rebar_concrete", 5.2), estimate_wall_loss_db("drywall", 5.2))

    def test_huber_lm_solver_resists_nlos_outliers(self):
        drones = plan_perch_ring(6, radius_m=8.0, alt_min_m=2.0, alt_max_m=5.0)
        truth = [2.1, -1.6, 1.1]
        # Inject 20% heavy positive NLOS multipath outliers (+1.8m!)
        meas = simulate_bistatic_ranges(drones, truth, noise_std_m=0.05, outlier_prob=0.20, outlier_bias_m=1.8, seed=12)
        res = solve_target_3d(drones, meas, huber_delta_m=0.35)
        err = math.sqrt(sum((a - b) ** 2 for a, b in zip(truth, res["estimated_xyz"])))
        self.assertLess(err, 0.35)
        self.assertGreaterEqual(res["outliers_downweighted"], 1)

    def test_uwb_anchor_self_calibration(self):
        drones = plan_perch_ring(6, radius_m=8.0)
        true_pos = [d["pos"] for d in drones]
        edges = simulate_uwb_ranges(true_pos, noise_std_m=0.04, seed=19)
        init_xy = [[p[0] + 0.4, p[1] - 0.35] for p in true_pos]
        cal = calibrate_uwb_anchors(6, edges, [p[2] for p in true_pos], init_xy=init_xy)
        self.assertTrue(cal["passed"])
        err_m = evaluate_calibration_error(true_pos, cal["calibrated_positions"])
        self.assertLess(err_m, 0.12)

    def test_vital_sign_dsp_recovers_breathing_and_heart_rate(self):
        _, phases = synthesize_csi_phase_series(duration_s=24.0, fs_hz=20.0, breath_bpm=16.0, heart_bpm=72.0, noise_rad=0.02)
        res = estimate_vitals(phases, fs_hz=20.0)
        self.assertTrue(res["presence_detected"])
        self.assertAlmostEqual(res["breath_bpm"], 16.0, delta=1.0)
        self.assertAlmostEqual(res["heart_bpm"], 72.0, delta=2.0)

    def test_multi_target_kalman_tracker(self):
        tracker = MultiTargetTracker()
        for step in range(5):
            tracks = tracker.step([[1.0 + step * 0.1, 0.0, 1.0], [-2.0, 1.5, 0.7]], dt=0.2)
        self.assertEqual(len(tracks), 2)
        self.assertTrue(all(t["confirmed"] for t in tracks))
        self.assertGreater(tracks[0]["speed_mps"], 0.1)

    def test_mission_state_machine_and_failsafes(self):
        mc = SwarmMissionController(num_drones=6, battery_rtl_pct=25.0)
        self.assertEqual(mc.advance([90] * 6), "TAKEOFF")
        self.assertEqual(mc.advance([88] * 6), "TRANSIT_TO_RING")
        self.assertEqual(mc.advance([85] * 6), "PERCHING")
        self.assertEqual(mc.advance([82] * 6), "CALIBRATING_UWB")
        self.assertEqual(mc.advance([80] * 6, uwb_rms_m=0.06), "SCANNING_RF")
        self.assertEqual(mc.advance([78] * 6, targets_locked=2), "TRACKING_TARGETS")
        self.assertEqual(mc.advance([78, 78, 22.0, 78, 78, 78]), "RTL_LAND")
        self.assertIn("low_battery", mc.abort_reason)
        drones = plan_perch_ring(6)
        self.assertEqual(len(export_px4_mission_json(drones)["vehicles"]), 6)

    def test_udp_and_session_recorder_replay(self):
        raw = encode_csi_packet("D1", 123456, 36, -55, [3, 4, -3, 4], {"D2": 8.0})
        pkt = decode_csi_packet(raw)
        self.assertAlmostEqual(pkt["subcarrier_amp"][0], 5.0)
        with tempfile.TemporaryDirectory() as tmp:
            sp = Path(tmp) / "cap.jsonl"
            with SessionRecorder(sp, metadata={"test": True}) as rec:
                rec.write_packet(pkt)
                rec.write_packet(pkt)
            meta, pkts = replay_session(sp)
            self.assertTrue(meta["test"])
            self.assertEqual(len(pkts), 2)

        srv = CsiUdpServer(host="127.0.0.1", port=0).start()
        try:
            send_mock_burst("127.0.0.1", srv.port, node_id="D3", count=4)
            deadline = time.time() + 2.0
            while len(srv.packets) < 4 and time.time() < deadline:
                time.sleep(0.05)
            self.assertEqual(len(srv.packets), 4)
        finally:
            srv.stop()

    def test_pose_ridge_baseline(self):
        X, Y = synthesize_paired_dataset(num_samples=180, n_features=32, seed=5)
        res = train_and_evaluate_ridge(X, Y)
        self.assertGreater(res["pck_at_20cm_pct"], 50.0)
        self.assertLess(res["mpjpe_cm"], 25.0)

    def test_live_sse_server_api_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            httpd = serve_live(Path(tmp), port=0, demo_mode=True)
            port = httpd.server_address[1]
            th = threading.Thread(target=httpd.serve_forever, daemon=True)
            th.start()
            try:
                data = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=3).read())
                self.assertTrue(data["ok"])
                self.assertEqual(len(data["frame"]["targets"]), 2)
            finally:
                httpd.shutdown()
                httpd.server_close()

    def test_hologram_v3_and_companion_files(self):
        drones = plan_perch_ring(6)
        frames = generate_mission_timeline(drones)
        truth = [1.0, 0.5, 1.0]
        res = solve_target_3d(drones, simulate_bistatic_ranges(drones, truth, 0.05))
        with tempfile.TemporaryDirectory() as tmp:
            p = write_hologram_html(
                Path(tmp) / "holo.html", drones,
                [{"name": "Subject-1", "pose": "standing", "true_xyz": truth, "solve": res,
                  "error_m": 0.03, "bpm_breath": 16, "trail": [truth]}],
                compute_rf_physics(5.2, 80.0), compute_rf_physics(60.0, 4000.0),
                frames,
                {"breath_bpm": 16.0, "breath_snr_db": 18.0, "heart_bpm": 72.0, "heart_snr_db": 10.0,
                 "spectrum_breath": [[10, 0.1], [16, 1.0]], "spectrum_heart": [[55, 0.1], [72, 0.8]]},
                {"mpjpe_cm": 2.0, "pck_at_20cm_pct": 100.0},
                {"rms_range_error_m": 0.03, "mean_anchor_error_cm": 4.2, "edges_used": 15},
            )
            txt = p.read_text(encoding="utf-8")
            self.assertIn("AERORF-SWARM v3", txt)
            self.assertIn("EventSource", txt)
            self.assertIn("wallSel", txt)
        py_compile.compile(str(ROOT / "ros2_bridge" / "aerorf_node.py"), doraise=True)
        py_compile.compile(str(ROOT / "ml" / "train_pose_torch.py"), doraise=True)
        ino = (ROOT / "firmware" / "esp32_s3_csi_node" / "esp32_s3_csi_node.ino").read_text(encoding="utf-8")
        self.assertIn("pkt_seq", ino)
        self.assertIn("connect_wifi", ino)


if __name__ == "__main__":
    unittest.main()
