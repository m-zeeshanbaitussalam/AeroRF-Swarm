# Changelog

## v0.3.0 — 2026-12-27
- Upgraded `locator.py` to adaptive **Huber-weighted Levenberg-Marquardt** (resists NLOS multipath outliers!).
- Added `uwb.py` — GPS-denied inter-drone **UWB anchor self-calibration** solver.
- Added `compute_link_budget()` in `physics.py` (RX power dBm, noise floor, SNR dB, max usable range).
- Added `recorder.py` — JSONL capture **SessionRecorder** & deterministic `replay_session()`.
- Added `server.py` — zero-dep **live SSE (`/events`) + `/api/status`** mission control streaming server.
- Upgraded `hologram.py` to v3 live console (wall-material live SNR selector, camera presets, keyboard shortcuts, rotor spin & traveling RF pulses, SSE live sync, UWB panel).
- Upgraded ESP32-S3 firmware v2 (`seq` counter, Wi-Fi auto-reconnect watchdog, `setSleep(false)`, heartbeat LED).

## v0.2.0 — 2026-12-27
- Added `dsp.py` (detrend + Hann + Goertzel vital-sign DSP with breathing-harmonic notch subtraction).
- Added `tracker.py` (3D constant-velocity Kalman filter + multi-target track manager).
- Added `mission.py` (Fly-and-Perch state machine, low-battery/heartbeat RTL failsafes, timeline frames, PX4 WGS84 export).
- Added `receiver.py` + `firmware/esp32_s3_csi_node/esp32_s3_csi_node.ino` (`aerorf_csi_v1` UDP protocol).
- Added `pose_model.py` + `ml/train_pose_torch.py` (ridge baseline & GPU PyTorch `CSIPoseNet`).
- Added `ros2_bridge/aerorf_node.py` (ROS 2 Jazzy + RViz2 MarkerArray bridge).
- Upgraded `hologram.py` to v2 Mission Control dashboard with timeline playback, wall overlay, dual-target trails & live FFT spectra.
- Added wall-penetration attenuation modeling (`drywall`–`rebar_concrete`) in `physics.py`.

## v0.1.0 — 2026-12-27
- Initial Phase-1 physics calculator, 3D multistatic solver, and offline 3D hologram viewer.
