<p align="center">
  <img src="assets/hero_banner.svg" alt="AeroRF-Swarm — Fly-and-Perch SAR Drone Swarm & 3D RF Hologram Platform by Muhammad Zeeshan" width="100%" />
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-blue.svg" alt="MIT License"></a>
  <img src="https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=white" alt="Python 3.9+">
  <img src="https://img.shields.io/badge/Core-Zero%20Dependencies-22c55e" alt="Zero Dependencies">
  <a href=".github/workflows/ci.yml"><img src="https://img.shields.io/badge/Tests-10%2F10%20passing-22c55e" alt="Tests Passing"></a>
  <img src="https://img.shields.io/badge/ESP32--S3-CSI%20Firmware-f97316" alt="ESP32-S3 Firmware">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy%20Bridge-0ea5e9" alt="ROS 2 Bridge">
</p>

<p align="center">
  <strong>An open-source, physics-grounded Search-and-Rescue (SAR) platform by <a href="https://github.com/m-zeeshanbaitussalam">Muhammad Zeeshan</a></strong><br/>
  Combining a <strong>Fly-and-Perch drone swarm</strong>, <strong>multistatic Wi-Fi CSI / mmWave 3D localization</strong>, <strong>Goertzel vital-sign DSP</strong>, <strong>UWB anchor self-calibration</strong>, <strong>ESP32-S3 firmware</strong>, a <strong>ROS 2 bridge</strong>, and a <strong>live SSE 3D holographic mission control viewer</strong>.
</p>

<p align="center">
  <a href="https://m-zeeshanbaitussalam.github.io/AeroRF-Swarm/demo_hologram.html">
    <img src="assets/demo_hologram.gif" alt="AeroRF-Swarm live 3D mission control & RF hologram demo" width="92%" />
  </a>
  <br />
  <sub><a href="https://m-zeeshanbaitussalam.github.io/AeroRF-Swarm/demo_hologram.html">Launch interactive 3D mission control demo →</a></sub>
</p>

---

## Why This Exists (The Real RF Physics)

Most "Wi-Fi hologram drone" concepts fail when you run the math:
- At **5.2 GHz** (`λ = 5.77 cm`), just **15 mm** of hovering drone vibration creates **187.3° of two-way phase error** — completely destroying breathing & pose phase.
- **80 MHz Wi-Fi bandwidth** gives `c / (2B) = 1.87 m` range resolution (vs. **3.7 cm** on 60 GHz mmWave with 4 GHz BW).
- Raw Wi-Fi CSI **cannot** produce optical-resolution skin/clothing holograms behind concrete.

**AeroRF-Swarm solves this cleanly with real engineering:**
1. **Fly → Perch → Calibrate → Scan:** Drones fly in staggered collision-free transit altitudes, land/perch around the target perimeter (eliminating rotor vibration), and self-calibrate their 3D coordinates via **UWB pairwise ranging**.
2. **Robust Multistatic 3D Solver:** Adaptive **Huber-weighted Levenberg-Marquardt** resists NLOS multipath outliers across all unique TX→Target→RX bistatic pairs.
3. **Honest Probabilistic Holograms:** Displays 17-joint parametric skeletons with **explicit GDOP uncertainty halos** and **live link-budget SNR warnings** so SAR operators never mistake AI inference for ground truth.

---

## System Architecture

<p align="center">
  <img src="assets/architecture.svg" alt="AeroRF-Swarm End-to-End Architecture" width="100%" />
</p>

---

## Interactive 3D Mission Control Viewer

Open **[docs/demo_hologram.html](docs/demo_hologram.html)** in any browser (works **100% offline, zero CDN dependencies**) — or stream live telemetry via SSE with `aerorf serve`:
- **Orbitable 3D tactical grid** with `ISO` / `TOP` / `SIDE` presets & keyboard shortcuts (`Space` Play/Pause, `W` Walls, `R` Reset)
- **Full mission timeline playback:** `PREFLIGHT → TAKEOFF → TRANSIT_TO_RING → PERCHING → CALIBRATING_UWB → SCANNING_RF → TRACKING_TARGETS → RTL_LAND`
- **Live wall-material SNR calculator:** switch between Line of Sight, Drywall, Wood, Brick, Concrete, and Rebar Concrete
- **Dual-target holographic skeletons** (standing + crouched) with torso capsules, Kalman trails, GDOP halos, spinning airborne rotors, and traveling RF pulse rays
- **Live Goertzel FFT spectra** for breathing (`0.1–0.5 Hz`) and heart rate (`0.8–2.0 Hz`)

---

## Quick Start (Zero External Dependencies)

```bash
git clone https://github.com/m-zeeshanbaitussalam/AeroRF-Swarm.git
cd AeroRF-Swarm
pip install -e .

# 1. Compare Wi-Fi 5.2 GHz vs mmWave 60 GHz physics & wall loss
aerorf physics --wall brick --vibration-mm 15

# 2. Run GPS-denied UWB anchor self-calibration (6 drones, 15 edges)
aerorf uwb-cal --drones 6 --noise-m 0.04

# 3. Extract breathing & heart rate from CSI phase
aerorf vitals --breath-bpm 16 --heart-bpm 72

# 4. Run full multi-target simulation with 15% NLOS outliers
aerorf simulate --drones 6 --noise-m 0.08 --outlier-prob 0.15 --out build/hologram.html

# 5. Launch live SSE Mission Control dashboard
aerorf serve --dir build --port 8090
```

Other commands: `aerorf train-baseline`, `aerorf mission`, `aerorf udp-test`, `aerorf record-demo`, `aerorf replay`.

---

## Verified Benchmarks

Full methodology & caveats in [docs/VERIFIED_BENCHMARKS.md](docs/VERIFIED_BENCHMARKS.md):

| Benchmark | Command | Verified Result |
|---|---|---|
| Full Unit Test Suite | `python -m unittest discover -s tests -v` | **10 / 10 OK** (`0.782s`) |
| UWB Self-Calibration (6 nodes) | `aerorf uwb-cal --noise-m 0.04` | **2.89 cm RMS**, **11.07 cm** mean 3D error |
| Huber-LM + 15% NLOS Outliers | `aerorf simulate --outlier-prob 0.15` | **5.2 cm** crouched / **28.2 cm** moving (5 outliers rejected) |
| Goertzel Vital-Sign DSP | `aerorf vitals --breath-bpm 16 --heart-bpm 72` | **15.9 BPM** (`30.6 dB`) / **72.0 BPM** (`19.6 dB`) |
| UDP Loopback (`aerorf_csi_v1`) | `aerorf udp-test --count 6` | **6 / 6 received**, `0` errors |
| Ridge Pose Baseline *(synthetic)* | `aerorf train-baseline` | **2.02 cm MPJPE**, **100.0% PCK@20** |

---

## Repository Structure

```text
AeroRF-Swarm/
├── src/aerorf/              # Core zero-dependency Python package (physics, locator, uwb, dsp, tracker, mission, receiver, recorder, pose_model, server, hologram, cli)
├── firmware/esp32_s3_csi_node/  # Arduino/ESP-IDF ESP32-S3 CSI streaming node firmware (v2)
├── ros2_bridge/             # ROS 2 Jazzy + RViz2 MarkerArray bridge (aerial-autonomy-stack compatible)
├── ml/                      # PyTorch CSIPoseNet trainer for real paired CSI + camera/LiDAR datasets
├── tests/                   # 10 unit & integration tests (incl. HTTP SSE loopback & firmware checks)
├── assets/                  # Hero banner & architecture SVGs
├── docs/                    # Verified benchmarks, safety/legal guide, offline 3D demo & Pages redirect
└── BOM.md                   # Phase-2 real hardware bill of materials
```

---

## Hardware Roadmap
- [x] **Phase 1 — Software Stack & Digital Twin:** Physics, Huber-LM 3D solver, UWB cal, Goertzel vitals, Kalman tracker, mission engine, UDP protocol, session recorder, live SSE 3D console
- [ ] **Phase 2 — Bench Rig:** 4–6× ESP32-S3 CSI nodes + DW3000 UWB ranging + webcam/MediaPipe paired dataset capture
- [ ] **Phase 3 — High-Res Sensor Fusion:** Add TI IWR6843ISK (60 GHz FMCW mmWave, `3.7 cm` range resolution) & train `ml/train_pose_torch.py`
- [ ] **Phase 4 — Autonomous Flight:** Mount on Pixhawk 6C Mini quadrotors running ROS 2 / PX4 (`aerial-autonomy-stack`)

See [BOM.md](BOM.md) for the complete hardware parts list and [docs/SAFETY_AND_LEGAL.md](docs/SAFETY_AND_LEGAL.md) for aviation, RF-spectrum, and privacy guidelines.

---

## Attribution & License

Original codebase authored by **Muhammad Zeeshan** under the **[MIT License](LICENSE)**.
Architectural inspiration (zero upstream code copied): [JacopoPan/aerial-autonomy-stack](https://github.com/JacopoPan/aerial-autonomy-stack) (MIT) and [ruvnet/RuView](https://github.com/ruvnet/RuView) (MIT). See [NOTICE.md](NOTICE.md).
