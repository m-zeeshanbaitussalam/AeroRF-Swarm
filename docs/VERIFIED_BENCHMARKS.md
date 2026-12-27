# Verified Local Benchmarks — AeroRF-Swarm v0.3.0

All measurements below were executed locally on **Python 3.14 (Windows x64, zero external dependencies)** using the exact commands listed in each section. **Synthetic/simulation metrics are explicitly marked** — real hardware performance will depend on antenna geometry, multipath, and calibration captures.

## 1. Unit Test Suite
```bash
python -m unittest discover -s tests -v
```
- **Result:** `10 / 10 OK` in `0.782s` (includes `py_compile` verification of `ros2_bridge/aerorf_node.py` and `ml/train_pose_torch.py`, plus ESP32-S3 `.ino` checks).

## 2. RF Physics & Link Budget (`aerorf physics --wall brick --vibration-mm 15`)
| Metric | Wi-Fi 5.2 GHz (80 MHz BW) | mmWave 60 GHz (4 GHz BW) |
|---|---:|---:|
| Wavelength | `5.77 cm` | `0.50 cm` |
| Range Resolution `c / (2B)` | `1.874 m` | `0.037 m` |
| 15 mm Vibration Phase Error | `187.3°` | `2,161.5°` |
| 2-Way Brick Wall Loss | `26.0 dB` | `64.0 dB` |
| 10 m Ring Cross-Range (12 m) | `6.9 cm` | `0.6 cm` |

Drywall 12 m link budget (`5.2 GHz, 80 MHz BW, 20 dBm TX, 2 dBi dipoles`):
- RX power `-84.9 dBm`, noise floor `-89.0 dBm`, **SNR `4.0 dB`**, max usable 10 dB-margin range **`8.5 m`**.

## 3. UWB Inter-Drone Self-Calibration (`aerorf uwb-cal --drones 6 --noise-m 0.04`)
- Pairwise edges: `15`
- RMS range residual: **`2.89 cm`** (`0.0289 m`)
- Mean canonical 3D anchor error: **`11.07 cm`**

## 4. Huber-LM Localization Under 15% NLOS Outliers (`aerorf simulate`)
- **Subject-1 (standing, moving):** `3` outlier links downweighted, `GDOP = 0.657`, 3D error **`28.22 cm`**
- **Subject-2 (crouched):** `2` outlier links downweighted, `GDOP = 0.649`, 3D error **`5.20 cm`**

## 5. Vital-Sign Goertzel DSP (`aerorf vitals --breath-bpm 16 --heart-bpm 72`)
- Breathing estimate: **`15.9 BPM`** (`SNR 30.6 dB`)
- Heart-rate estimate: **`72.0 BPM`** (`SNR 19.6 dB`)

## 6. AI Pose Baseline (*Synthetic Forward Model Only*)
- `train_samples = 160`, `val_samples = 40`
- Held-out `MPJPE = 2.02 cm`, `PCK@20cm = 100.0%`
- **Important:** Replace synthetic captures with real paired ESP32-S3 CSI + camera/LiDAR data using `ml/train_pose_torch.py` before making real-world pose claims.
