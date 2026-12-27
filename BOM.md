# Hardware Bill of Materials (Phase-2 Real Prototype)

| Subsystem | Recommended Part | Role |
|---|---|---|
| Airframe (×4–6) | 250–350 mm quad with perch landing skids + prop guards | Fly-and-perch static perimeter ring |
| Flight Controller | Pixhawk 6C Mini (PX4 / ArduPilot) | Autonomous offboard waypoint & landing |
| Companion Computer | Raspberry Pi Zero 2 W / Jetson Orin Nano (for AI leader) | ROS 2 + Zenoh bridge + edge fusion |
| Wi-Fi CSI Node | ESP32-S3-DevKitC / C6 with external dipole | RuView-compatible TDM CSI streaming |
| Inter-Drone Ranging | DW3000 UWB module (±5–10 cm) | Exact anchor geometry (mandatory for 3D!) |
| High-Res Pose Upgrade | TI IWR6843ISK (60 GHz FMCW mmWave, 4 GHz BW) | 3.75 cm range resolution + point cloud |
| Ground Base Station | Laptop / RTX GPU (or Jetson AGX Orin) | Multistatic solver + pose inference + 3D UI |
