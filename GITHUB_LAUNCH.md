# GitHub Launch Playbook — AeroRF-Swarm (Flagship Repo)

## 1. Repository Name & Description (GitHub "About" Box)
- **Name:** `AeroRF-Swarm`
- **Description:** `Fly-and-Perch SAR drone swarm digital twin: multistatic Wi-Fi CSI / mmWave 3D localization, UWB self-cal, Goertzel vitals, Kalman tracker, ESP32-S3 firmware, ROS 2 bridge & live 3D hologram viewer.`
- **Website (after enabling GitHub Pages):** `https://m-zeeshanbaitussalam.github.io/AeroRF-Swarm/demo_hologram.html` *(host `/docs` to give visitors a 1-click live 3D hologram demo!)*

## 2. Social Preview Image
Upload `assets/hero_banner.svg` (or convert it to `1280×640` PNG in any browser/Canva) under **Settings → General → Social preview** so links shared on X, LinkedIn, Reddit, and Discord render with a pro preview card!

## 3. GitHub Topics (max 12–15)
`drone-swarm`, `wifi-sensing`, `channel-state-information`, `esp32-s3`, `mmwave`, `uwb`, `search-and-rescue`, `px4`, `ros2`, `digital-twin`, `kalman-filter`, `3d-localization`, `python`, `robotics`

## 4. Release `v0.3.0` Notes
- Flagship public release authored by **Muhammad Zeeshan** (MIT License).
- Complete zero-dependency Python stack + ESP32-S3 CSI firmware v2 + ROS 2 Jazzy bridge + PyTorch `CSIPoseNet` trainer + offline/SSE 3D holographic mission control viewer.
- 10/10 verified unit & integration tests with honest physics limits and synthetic-vs-real benchmark separation.

## 5. Launch Post Drafts

### X / Twitter / LinkedIn
> I built **AeroRF-Swarm** — an open-source Search & Rescue Fly-and-Perch drone swarm platform combining multistatic Wi-Fi CSI / mmWave 3D localization, UWB anchor self-calibration, Goertzel breathing/HR DSP, Huber-LM outlier rejection, ESP32-S3 CSI firmware, a ROS 2 bridge, and a live 3D holographic mission control viewer.
>
> Zero fake "through-wall 4K hologram" hype — backed by real RF physics (`15 mm` rotor vibration = `187°` phase error at 5.2 GHz, which is why the swarm **flies → perches → calibrates → scans**).
>
> Zero core dependencies · 10/10 tests passing · MIT licensed:
> `https://github.com/m-zeeshanbaitussalam/AeroRF-Swarm`

### Reddit (`r/robotics`, `r/esp32`, `r/drones`) / Show HN
> **Show HN: AeroRF-Swarm – Physics-grounded SAR Fly-and-Perch Drone Swarm & RF 3D Localization Stack**
>
> After looking at Wi-Fi CSI pose repos and open-source drone swarms, I built a zero-dependency digital twin + ESP32-S3 firmware + ROS 2 bridge exploring what actually works physically vs. what breaks (vibration phase error, bandwidth range res, brick/rebar wall attenuation, NLOS multipath outliers). Includes an offline interactive 3D hologram viewer (`demo_hologram.html`) with live SSE streaming.

## 6. Push Commands
```powershell
cd "f:\GitHub_Portfolio_Zeeshan\AeroRF-Swarm"
git init -b main
git add .
git commit -m "feat: AeroRF-Swarm v0.3.0 flagship release"
git remote add origin https://github.com/m-zeeshanbaitussalam/AeroRF-Swarm.git
git push -u origin main
git tag v0.3.0
git push origin v0.3.0
```
