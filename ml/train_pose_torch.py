"""PyTorch 3D Pose Trainer (CSIPoseNet) for real paired ESP32-S3 CSI + MediaPipe/MM-Fi captures.

Install dependencies on a GPU machine:
    pip install torch numpy

Usage:
    python ml/train_pose_torch.py --data paired_csi_pose.npz --epochs 80 --out models/csi_posenet.pt
"""
import argparse


def build_model(in_dim: int, out_dim: int = 51):
    import torch.nn as nn

    return nn.Sequential(
        nn.Linear(in_dim, 256),
        nn.LayerNorm(256),
        nn.GELU(),
        nn.Dropout(0.15),
        nn.Linear(256, 256),
        nn.LayerNorm(256),
        nn.GELU(),
        nn.Dropout(0.15),
        nn.Linear(256, out_dim),
    )


def main():
    parser = argparse.ArgumentParser(description="Train CSIPoseNet on paired CSI + 17x3 skeleton data.")
    parser.add_argument("--data", required=True, help="NPZ archive with arrays X [N, F] and Y [N, 51]")
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--out", default="models/csi_posenet.pt")
    args = parser.parse_args()

    try:
        import numpy as np
        import torch
        from torch.utils.data import DataLoader, TensorDataset
    except ImportError as exc:
        raise SystemExit(f"Install torch & numpy first: {exc}")

    npz = np.load(args.data)
    X = torch.tensor(npz["X"], dtype=torch.float32)
    Y = torch.tensor(npz["Y"], dtype=torch.float32)
    cut = int(len(X) * 0.8)
    tr_dl = DataLoader(TensorDataset(X[:cut], Y[:cut]), batch_size=32, shuffle=True)
    X_va, Y_va = X[cut:], Y[cut:]

    device = "cuda" if torch.cuda.is_available() else "cpu"
    model = build_model(X.shape[1], Y.shape[1]).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    loss_fn = torch.nn.SmoothL1Loss()

    for ep in range(1, args.epochs + 1):
        model.train()
        for bx, by in tr_dl:
            bx, by = bx.to(device), by.to(device)
            opt.zero_grad()
            loss = loss_fn(model(bx), by)
            loss.backward()
            opt.step()
        if ep % 10 == 0 or ep == args.epochs:
            model.eval()
            with torch.no_grad():
                pred = model(X_va.to(device)).cpu().view(-1, 17, 3)
                truth = Y_va.view(-1, 17, 3)
                errs = torch.linalg.norm(pred - truth, dim=-1)
                mpjpe_cm = errs.mean().item() * 100.0
                pck20 = (errs <= 0.20).float().mean().item() * 100.0
            print(f"Epoch {ep:03d} | val MPJPE: {mpjpe_cm:.2f} cm | PCK@20cm: {pck20:.1f}%")

    torch.save({"state_dict": model.state_dict(), "in_dim": X.shape[1]}, args.out)
    print(f"Saved model to {args.out}")


if __name__ == "__main__":
    main()
