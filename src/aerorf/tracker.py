"""3D Constant-Velocity Kalman Filter & Multi-Target Track Manager (pure Python)."""
import math


class Kalman3D:
    """Decoupled 3-axis constant-velocity Kalman filter [pos, vel] per axis."""

    def __init__(self, init_xyz, process_var: float = 0.05, meas_var: float = 0.04):
        self.x = [float(init_xyz[0]), float(init_xyz[1]), float(init_xyz[2])]
        self.v = [0.0, 0.0, 0.0]
        # Per-axis 2x2 covariance [[p_pp, p_pv], [p_pv, p_vv]]
        self.P = [[[0.5, 0.0], [0.0, 1.0]] for _ in range(3)]
        self.q = process_var
        self.r = meas_var

    def predict(self, dt: float):
        for k in range(3):
            self.x[k] += self.v[k] * dt
            p00, p01 = self.P[k][0]
            p10, p11 = self.P[k][1]
            # F P F^T + Q
            np00 = p00 + dt * (p10 + p01) + dt * dt * p11 + self.q * dt * dt
            np01 = p01 + dt * p11
            np11 = p11 + self.q * dt
            self.P[k] = [[np00, np01], [np01, np11]]

    def update(self, meas_xyz):
        for k in range(3):
            z = float(meas_xyz[k])
            y = z - self.x[k]
            p00, p01 = self.P[k][0]
            p10, p11 = self.P[k][1]
            s = p00 + self.r
            k0 = p00 / s
            k1 = p10 / s
            self.x[k] += k0 * y
            self.v[k] += k1 * y
            self.P[k] = [
                [(1.0 - k0) * p00, (1.0 - k0) * p01],
                [p10 - k1 * p00, p11 - k1 * p01],
            ]

    @property
    def position(self) -> list:
        return [round(c, 3) for c in self.x]

    @property
    def velocity(self) -> list:
        return [round(c, 3) for c in self.v]


class MultiTargetTracker:
    """Nearest-neighbor multi-target track manager with confirmation & trail history."""

    def __init__(self, gate_m: float = 1.8, max_missed: int = 8, confirm_hits: int = 3):
        self.gate_m = gate_m
        self.max_missed = max_missed
        self.confirm_hits = confirm_hits
        self._next_id = 1
        self.tracks = {}

    def step(self, detections: list, dt: float = 0.2) -> list:
        """Update tracker with list of 3D position tuples [(x,y,z), ...]."""
        for tr in self.tracks.values():
            tr["kf"].predict(dt)
            tr["missed"] += 1

        used_det = set()
        for tid, tr in sorted(self.tracks.items()):
            pred = tr["kf"].x
            best_j, best_d = None, self.gate_m
            for j, det in enumerate(detections):
                if j in used_det:
                    continue
                d = math.sqrt(sum((pred[k] - det[k]) ** 2 for k in range(3)))
                if d < best_d:
                    best_d, best_j = d, j
            if best_j is not None:
                used_det.add(best_j)
                tr["kf"].update(detections[best_j])
                tr["hits"] += 1
                tr["missed"] = 0
                tr["trail"].append(tr["kf"].position)
                if len(tr["trail"]) > 60:
                    tr["trail"].pop(0)

        for j, det in enumerate(detections):
            if j not in used_det:
                tid = f"T{self._next_id}"
                self._next_id += 1
                kf = Kalman3D(det)
                self.tracks[tid] = {
                    "id": tid,
                    "kf": kf,
                    "hits": 1,
                    "missed": 0,
                    "trail": [kf.position],
                }

        # Prune stale tracks
        stale = [tid for tid, tr in self.tracks.items() if tr["missed"] > self.max_missed]
        for tid in stale:
            del self.tracks[tid]

        out = []
        for tr in self.tracks.values():
            out.append({
                "id": tr["id"],
                "pos": tr["kf"].position,
                "vel": tr["kf"].velocity,
                "speed_mps": round(math.sqrt(sum(v * v for v in tr["kf"].velocity)), 3),
                "hits": tr["hits"],
                "confirmed": tr["hits"] >= self.confirm_hits,
                "missed": tr["missed"],
                "trail": tr["trail"],
            })
        return out
