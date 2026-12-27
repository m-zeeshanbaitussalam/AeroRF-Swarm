"""GPS-denied UWB inter-drone anchor self-calibration solver (pairwise ranges + barometer Z)."""
import math
import random


def _d3(a, b) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def simulate_uwb_ranges(true_positions: list, noise_std_m: float = 0.05, seed: int = 19) -> list:
    rng = random.Random(seed)
    edges = []
    n = len(true_positions)
    for i in range(n):
        for j in range(i + 1, n):
            edges.append((i, j, _d3(true_positions[i], true_positions[j]) + rng.gauss(0.0, noise_std_m)))
    return edges


def _to_canonical_frame(positions: list) -> list:
    """Rigid-align nodes so D0=(0,0,z0), D1=(+x,0,z1), D2 has y>=0 (removes translation/rotation gauge)."""
    if len(positions) < 3:
        return [list(p) for p in positions]
    ox, oy = positions[0][0], positions[0][1]
    shifted = [[p[0] - ox, p[1] - oy, p[2]] for p in positions]
    dx, dy = shifted[1][0], shifted[1][1]
    ang = -math.atan2(dy, dx)
    ca, sa = math.cos(ang), math.sin(ang)
    rot = [[p[0] * ca - p[1] * sa, p[0] * sa + p[1] * ca, p[2]] for p in shifted]
    if rot[2][1] < 0:
        rot = [[p[0], -p[1], p[2]] for p in rot]
    return rot


def calibrate_uwb_anchors(
    num_nodes: int,
    edges: list,
    altitudes_m: list,
    init_xy: list = None,
    max_iter: int = 150,
    lr: float = 0.12,
) -> dict:
    """Recover 3D anchor coordinates (fixed barometer Z) from pairwise UWB ranges via stress minimization."""
    if init_xy is not None:
        pts = [[float(init_xy[i][0]), float(init_xy[i][1]), float(altitudes_m[i])] for i in range(num_nodes)]
    else:
        # Spread around circle with rough radius from mean horizontal distance
        mean_d = sum(d for _, _, d in edges) / max(1, len(edges))
        r = max(2.0, mean_d * 0.65)
        pts = [
            [r * math.cos(2.0 * math.pi * i / num_nodes),
             r * math.sin(2.0 * math.pi * i / num_nodes),
             float(altitudes_m[i])]
            for i in range(num_nodes)
        ]

    for _ in range(max_iter):
        grad_x = [0.0] * num_nodes
        grad_y = [0.0] * num_nodes
        for i, j, target_d in edges:
            dx = pts[i][0] - pts[j][0]
            dy = pts[i][1] - pts[j][1]
            dz = pts[i][2] - pts[j][2]
            dist = max(1e-6, math.sqrt(dx * dx + dy * dy + dz * dz))
            coeff = (dist - target_d) / dist
            grad_x[i] += coeff * dx
            grad_y[i] += coeff * dy
            grad_x[j] -= coeff * dx
            grad_y[j] -= coeff * dy

        scale = lr / max(1, num_nodes - 1)
        for i in range(num_nodes):
            pts[i][0] -= scale * grad_x[i]
            pts[i][1] -= scale * grad_y[i]

    residuals = [abs(_d3(pts[i], pts[j]) - d) for i, j, d in edges]
    rms_m = math.sqrt(sum(r * r for r in residuals) / max(1, len(residuals)))
    aligned = _to_canonical_frame(pts)
    return {
        "calibrated_positions": [[round(v, 3) for v in p] for p in aligned],
        "rms_range_error_m": round(rms_m, 4),
        "edges_used": len(edges),
        "passed": rms_m <= 0.15,
    }


def evaluate_calibration_error(true_positions: list, calibrated_positions: list) -> float:
    """Compare solved coordinates against ground truth after canonical rigid alignment."""
    t_can = _to_canonical_frame(true_positions)
    c_can = _to_canonical_frame(calibrated_positions)
    errs = [_d3(a, b) for a, b in zip(t_can, c_can)]
    return round(sum(errs) / max(1, len(errs)), 4)
