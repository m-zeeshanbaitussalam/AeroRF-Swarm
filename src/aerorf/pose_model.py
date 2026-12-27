"""AI CSI -> 17-keypoint 3D skeleton baseline trainer & evaluator (honest metrics)."""
import math
import random

JOINT_NAMES = (
    "head", "neck", "l_shoulder", "r_shoulder", "l_elbow", "r_elbow",
    "l_wrist", "r_wrist", "chest", "pelvis", "l_hip", "r_hip",
    "l_knee", "r_knee", "l_ankle", "r_ankle", "root",
)


def make_parametric_skeleton(pose_type: str = "standing", sway: float = 0.0, breath: float = 0.0) -> list:
    """Return 17 local 3D joints (x, y, z) in meters relative to floor root (0,0,0)."""
    b = breath * 0.03
    if pose_type == "crouched":
        return [
            [sway * 0.3, 0.14, 1.02], [sway * 0.2, 0.10, 0.86],
            [-0.21, 0.08, 0.80], [0.21, 0.08, 0.80],
            [-0.26, 0.24, 0.60], [0.26, 0.24, 0.60],
            [-0.22, 0.38, 0.48], [0.22, 0.38, 0.48],
            [0.0, 0.09 + b, 0.68], [0.0, -0.02, 0.48],
            [-0.12, -0.01, 0.46], [0.12, -0.01, 0.46],
            [-0.15, 0.28, 0.34], [0.15, 0.28, 0.34],
            [-0.14, 0.08, 0.04], [0.14, 0.08, 0.04],
            [0.0, 0.0, 0.0],
        ]
    # Standing / walking
    stride = sway * 0.24
    return [
        [0.0, 0.0, 1.66], [0.0, 0.0, 1.44],
        [-0.21, 0.0, 1.38], [0.21, 0.0, 1.38],
        [-0.29, stride * 0.5, 1.09], [0.29, -stride * 0.5, 1.09],
        [-0.31, stride * 0.8, 0.82], [0.31, -stride * 0.8, 0.82],
        [0.0, b, 1.18], [0.0, 0.0, 0.90],
        [-0.12, 0.0, 0.88], [0.12, 0.0, 0.88],
        [-0.13, -stride * 0.6, 0.46], [0.13, stride * 0.6, 0.46],
        [-0.13, -stride, 0.04], [0.13, stride, 0.04],
        [0.0, 0.0, 0.0],
    ]


def synthesize_paired_dataset(num_samples: int = 240, n_features: int = 32, seed: int = 7) -> tuple:
    """Create paired synthetic (CSI feature vector, 17x3 skeleton) dataset for pipeline testing.

    IMPORTANT: Real deployment MUST replace this synthetic forward model with real paired
    ESP32-S3 CSI + camera/LiDAR (e.g. MediaPipe or MM-Fi) training captures.
    """
    rng = random.Random(seed)
    # Fixed random linear mixing matrix simulating multipath projection
    W = [[rng.gauss(0.0, 0.4) for _ in range(51)] for _ in range(n_features)]
    X, Y = [], []
    for i in range(num_samples):
        pose_type = "crouched" if (i % 3 == 0) else "standing"
        sway = rng.uniform(-1.0, 1.0)
        breath = rng.uniform(-1.0, 1.0)
        skel = make_parametric_skeleton(pose_type, sway=sway, breath=breath)
        flat_y = [coord for j in skel for coord in j]
        # Synthetic CSI features = linear projection + realistic noise
        feat = []
        for f in range(n_features):
            val = sum(W[f][k] * flat_y[k] for k in range(51)) + rng.gauss(0.0, 0.12)
            feat.append(val)
        X.append(feat)
        Y.append(flat_y)
    return X, Y


def _solve_linear_system(A, b):
    """Gaussian elimination with partial pivoting for small ridge normal equations."""
    n = len(b)
    M = [A[r][:] + [b[r]] for r in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[piv] = M[piv], M[col]
        if abs(M[col][col]) < 1e-12:
            continue
        inv = 1.0 / M[col][col]
        for c in range(col, n + 1):
            M[col][c] *= inv
        for r in range(n):
            if r != col:
                fac = M[r][col]
                for c in range(col, n + 1):
                    M[r][c] -= fac * M[col][c]
    return [M[r][n] for r in range(n)]


def train_and_evaluate_ridge(X: list, Y: list, ridge_lambda: float = 0.5, split: float = 0.8) -> dict:
    """Train closed-form ridge baseline CSI->51D pose regressor and report honest val MPJPE & PCK@20."""
    n = len(X)
    cut = int(n * split)
    X_tr, Y_tr = X[:cut], Y[:cut]
    X_va, Y_va = X[cut:], Y[cut:]
    d = len(X_tr[0])
    out_dim = len(Y_tr[0])

    # Add bias term
    Xb_tr = [row + [1.0] for row in X_tr]
    Xb_va = [row + [1.0] for row in X_va]
    db = d + 1

    # X^T X + λI
    xtx = [[0.0] * db for _ in range(db)]
    for row in Xb_tr:
        for i in range(db):
            ri = row[i]
            for j in range(db):
                xtx[i][j] += ri * row[j]
    for i in range(d):  # Don't regularize bias
        xtx[i][i] += ridge_lambda

    # Solve one weight vector per output coordinate
    weights = []
    for o in range(out_dim):
        rhs = [sum(Xb_tr[s][i] * Y_tr[s][o] for s in range(len(Xb_tr))) for i in range(db)]
        weights.append(_solve_linear_system(xtx, rhs))

    # Evaluate on held-out validation split
    joint_errors_m = []
    pck_hits = 0
    total_joints = 0
    for row, target in zip(Xb_va, Y_va):
        pred = [sum(weights[o][i] * row[i] for i in range(db)) for o in range(out_dim)]
        for j in range(17):
            err = math.sqrt(sum((pred[3 * j + k] - target[3 * j + k]) ** 2 for k in range(3)))
            joint_errors_m.append(err)
            if err <= 0.20:  # 20 cm threshold
                pck_hits += 1
            total_joints += 1

    mpjpe_cm = (sum(joint_errors_m) / max(1, len(joint_errors_m))) * 100.0
    pck_20 = (pck_hits / max(1, total_joints)) * 100.0
    return {
        "model": "ridge_baseline_pure_python",
        "train_samples": len(X_tr),
        "val_samples": len(X_va),
        "mpjpe_cm": round(mpjpe_cm, 2),
        "pck_at_20cm_pct": round(pck_20, 2),
        "note": "Synthetic benchmark only — replace with real paired ESP32-S3 CSI + camera/LiDAR captures.",
    }
