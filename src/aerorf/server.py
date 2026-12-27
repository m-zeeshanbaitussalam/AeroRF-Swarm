"""Live HTTP + Server-Sent Events (SSE) ground station server (zero external deps)."""
import http.server
import json
import math
from pathlib import Path
import time

from .locator import plan_perch_ring, simulate_bistatic_ranges, solve_target_3d
from .tracker import MultiTargetTracker


def make_live_handler(build_dir: Path, demo_mode: bool = True, udp_server=None):
    tracker = MultiTargetTracker()
    drones = plan_perch_ring(6, radius_m=8.0)
    state = {"tick": 0, "started": time.time()}

    def compute_live_frame():
        state["tick"] += 1
        k = state["tick"]
        t = k * 0.25
        # Subject-1 walks gently in an oval; Subject-2 remains seated/crouched
        t1 = [1.8 * math.cos(t * 0.35), 1.4 * math.sin(t * 0.35), 1.05]
        t2 = [-1.7, 1.15, 0.65]
        s1 = solve_target_3d(drones, simulate_bistatic_ranges(drones, t1, 0.07, outlier_prob=0.12, seed=k * 7))
        s2 = solve_target_3d(drones, simulate_bistatic_ranges(drones, t2, 0.06, outlier_prob=0.05, seed=k * 11 + 3))
        tracks = tracker.step([s1["estimated_xyz"], s2["estimated_xyz"]], dt=0.25)
        udp_rx = len(udp_server.packets) if udp_server is not None else 0
        return {
            "tick": k,
            "ts": round(time.time(), 2),
            "mode": "demo_sim" if demo_mode else "udp_live",
            "udp_packets": udp_rx,
            "drones": drones,
            "targets": [
                {"name": "Subject-1", "pose": "standing", "solve": s1, "kalman_pos": tracks[0]["pos"],
                 "speed_mps": tracks[0]["speed_mps"], "outliers_rejected": s1["outliers_downweighted"]},
                {"name": "Subject-2", "pose": "crouched", "solve": s2, "kalman_pos": tracks[1]["pos"],
                 "speed_mps": tracks[1]["speed_mps"], "outliers_rejected": s2["outliers_downweighted"]},
            ],
        }

    class AeroRfLiveHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=str(build_dir), **kwargs)

        def log_message(self, format, *args):  # Keep console clean
            pass

        def do_GET(self):
            if self.path == "/api/status":
                body = json.dumps({
                    "ok": True,
                    "uptime_s": round(time.time() - state["started"], 1),
                    "frame": compute_live_frame(),
                }).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    for _ in range(100000):
                        msg = f"data: {json.dumps(compute_live_frame())}\n\n".encode("utf-8")
                        self.wfile.write(msg)
                        self.wfile.flush()
                        time.sleep(0.25)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            super().do_GET()

    return AeroRfLiveHandler


def serve_live(build_dir: Path, port: int = 8090, demo_mode: bool = True, udp_server=None):
    handler = make_live_handler(Path(build_dir), demo_mode=demo_mode, udp_server=udp_server)
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", port), handler)
    return httpd
