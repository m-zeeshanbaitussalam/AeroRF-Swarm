"""Swarm perch-ring planner & robust Huber-weighted adaptive LM 3D multistatic solver."""
import math
import random


def plan_perch_ring(num_drones: int = 6, radius_m: float = 8.0, alt_min_m: float = 2.2,
                    alt_max_m: float = 4.6, center=(0.0, 0.0)) -> list:
    """Place drones around target perimeter with staggered elevations for better 3D vertical GDOP."""
    if num_drones < 4:
        raise ValueError("Need at least 4 drones for unambiguous 3D multistatic localization.")
    cx, cy = center
    drones = []
    for i in range(num_drones):
        ang = (2.0 * math.pi * i) / num_drones
        z = alt_min_m if (i % 2 == 0) else alt_max_m
        drones.append({
            "id": f"D{i + 1}",
            "role": "TX/RX" if i == 0 else "RX",
            "mode": "perched",
            "pos": [round(cx + radius_m * math.cos(ang), 3),
                    round(cy + radius_m * math.sin(ang), 3),
                    round(z, 3)],
        })
    return drones


def _dist(a, b) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def simulate_bistatic_ranges(drones: list, target_xyz, noise_std_m: float = 0.08,
                             outlier_prob: float = 0.0, outlier_bias_m: float = 1.6,
                             seed: int = 7) -> list:
    """Generate synthetic bistatic path lengths d(TX->T)+d(T->RX), optionally with NLOS outliers."""
    rng = random.Random(seed)
    meas = []
    n = len(drones)
    for i in range(n):
        for j in range(i + 1, n):
            pi = drones[i]["pos"]
            pj = drones[j]["pos"]
            true_sum = _dist(pi, target_xyz) + _dist(pj, target_xyz)
            err = rng.gauss(0.0, noise_std_m)
            if outlier_prob > 0.0 and rng.random() < outlier_prob:
                err += abs(rng.gauss(outlier_bias_m, 0.35))  # NLOS always adds positive excess path
            meas.append((i, j, true_sum + err))
    return meas


def _solve_3x3(A, b):
    M = [A[r][:] + [b[r]] for r in range(3)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(M[r][col]))
        M[col], M[piv] = M[piv], M[col]
        if abs(M[col][col]) < 1e-12:
            return [0.0, 0.0, 0.0]
        inv = 1.0 / M[col][col]
        for c in range(col, 4):
            M[col][c] *= inv
        for r in range(3):
            if r != col:
                fac = M[r][col]
                for c in range(col, 4):
                    M[r][c] -= fac * M[col][c]
    return [M[r][3] for r in range(3)]


def _huber_cost_and_weights(residuals: list, delta: float):
    cost = 0.0
    weights = []
    for r in residuals:
        ar = abs(r)
        if ar <= delta:
            cost += 0.5 * r * r
            weights.append(1.0)
        else:
            cost += delta * (ar - 0.5 * delta)
            weights.append(delta / ar)
    return cost, weights


def solve_target_3d(
    drones: list,
    measurements: list,
    initial=(0.0, 0.0, 1.0),
    max_iter: int = 40,
    huber_delta_m: float = 0.35,
) -> dict:
    """Adaptive Levenberg-Marquardt with Huber robust loss (resists NLOS multipath outliers)."""
    p = [float(initial[0]), float(initial[1]), float(initial[2])]
    lam = 1e-2

    def eval_res(pt):
        rs = []
        grads = []
        for i, j, m_dist in measurements:
            a, b = drones[i]["pos"], drones[j]["pos"]
            da = max(1e-6, _dist(pt, a))
            db = max(1e-6, _dist(pt, b))
            rs.append((da + db) - m_dist)
            grads.append([(pt[k] - a[k]) / da + (pt[k] - b[k]) / db for k in range(3)])
        return rs, grads

    residuals, grads = eval_res(p)
    cost, weights = _huber_cost_and_weights(residuals, huber_delta_m)

    for _ in range(max_iter):
        jtj = [[0.0] * 3 for _ in range(3)]
        jtr = [0.0] * 3
        for r, g, w in zip(residuals, grads, weights):
            for rr in range(3):
                jtr[rr] -= w * g[rr] * r
                for cc in range(3):
                    jtj[rr][cc] += w * g[rr] * g[cc]
        damped = [jtj[k][:] for k in range(3)]
        for k in range(3):
            damped[k][k] += lam * max(1.0, jtj[k][k])

        step = _solve_3x3(damped, jtr)
        step_norm = math.sqrt(sum(s * s for s in step))
        cand = [p[k] + step[k] for k in range(3)]
        cand_res, cand_grads = eval_res(cand)
        cand_cost, cand_weights = _huber_cost_and_weights(cand_res, huber_delta_m)

        if cand_cost < cost:
            p, residuals, grads, cost, weights = cand, cand_res, cand_grads, cand_cost, cand_weights
            lam = max(1e-6, lam * 0.3)
            if step_norm < 1e-5:
                break
        else:
            lam = min(1e6, lam * 5.0)
            if lam >= 1e6:
                break

    # Compute inlier RMS & GDOP
    inliers = [r for r in residuals if abs(r) <= huber_delta_m * 1.5]
    outliers = len(residuals) - len(inliers)
    rms_m = math.sqrt(sum(r * r for r in inliers) / max(1, len(inliers))) if inliers else (
        math.sqrt(sum(r * r for r in residuals) / max(1, len(residuals)))
    )

    jtj = [[0.0] * 3 for _ in range(3)]
    for g, w in zip(grads, weights):
        for rr in range(3):
            for cc in range(3):
                jtj[rr][cc] += w * g[rr] * g[cc]
    inv_diag = 0.0
    for axis in range(3):
        e = [1.0 if k == axis else 0.0 for k in range(3)]
        col = _solve_3x3(jtj, e)
        inv_diag += max(0.0, col[axis])
    gdop = math.sqrt(inv_diag)
    est_uncertainty_m = max(0.05, rms_m * gdop)

    return {
        "estimated_xyz": [round(v, 3) for v in p],
        "rms_residual_m": round(rms_m, 4),
        "gdop": round(gdop, 3),
        "uncertainty_radius_m": round(est_uncertainty_m, 3),
        "links_used": len(measurements),
        "outliers_downweighted": outliers,
    }
