"""Fly-and-Perch swarm mission state machine, battery RTL failsafe & PX4 mission export."""
import math

STATES = (
    "PREFLIGHT",
    "TAKEOFF",
    "TRANSIT_TO_RING",
    "PERCHING",
    "CALIBRATING_UWB",
    "SCANNING_RF",
    "TRACKING_TARGETS",
    "RELOCATING",
    "RTL_LAND",
    "COMPLETE",
)


def generate_mission_timeline(drones: list, launch_xy=(0.0, -14.0), cruise_base_m: float = 6.0) -> list:
    """Build deterministic keyframe animation & waypoint states for the entire SAR mission."""
    n = len(drones)
    frames = []
    # Base launch cluster
    base_pos = []
    for i in range(n):
        row, col = divmod(i, 3)
        base_pos.append([round(launch_xy[0] + (col - 1) * 1.4, 2), round(launch_xy[1] + row * 1.4, 2), 0.15])

    def add_phase(phase, steps, fn):
        for s in range(steps):
            frac = s / max(1, steps - 1)
            snap = fn(frac)
            frames.append({"phase": phase, "progress": round(frac, 3), "drones": snap})

    add_phase("PREFLIGHT", 4, lambda f: [{"id": drones[i]["id"], "role": drones[i]["role"], "mode": "armed",
                                          "battery": 100.0, "pos": base_pos[i]} for i in range(n)])
    add_phase("TAKEOFF", 8, lambda f: [{"id": drones[i]["id"], "role": drones[i]["role"], "mode": "climb",
                                        "battery": round(100.0 - 2.0 * f, 1),
                                        "pos": [base_pos[i][0], base_pos[i][1], round(0.15 + (cruise_base_m + i * 0.65) * f, 2)]}
                                       for i in range(n)])
    add_phase("TRANSIT_TO_RING", 14, lambda f: [
        {"id": drones[i]["id"], "role": drones[i]["role"], "mode": "transit",
         "battery": round(98.0 - 8.0 * f, 1),
         "pos": [
             round(base_pos[i][0] + (drones[i]["pos"][0] - base_pos[i][0]) * f, 2),
             round(base_pos[i][1] + (drones[i]["pos"][1] - base_pos[i][1]) * f, 2),
             round(0.15 + cruise_base_m + i * 0.65, 2),
         ]}
        for i in range(n)
    ])
    add_phase("PERCHING", 8, lambda f: [
        {"id": drones[i]["id"], "role": drones[i]["role"], "mode": "perching" if f < 1 else "perched",
         "battery": round(90.0 - 2.0 * f, 1),
         "pos": [
             drones[i]["pos"][0],
             drones[i]["pos"][1],
             round((0.15 + cruise_base_m + i * 0.65) * (1.0 - f) + drones[i]["pos"][2] * f, 2),
         ]}
        for i in range(n)
    ])
    add_phase("CALIBRATING_UWB", 6, lambda f: [
        {"id": drones[i]["id"], "role": drones[i]["role"], "mode": "uwb_cal",
         "battery": round(88.0 - 0.5 * f, 1), "pos": drones[i]["pos"][:]}
        for i in range(n)
    ])
    add_phase("SCANNING_RF", 16, lambda f: [
        {"id": drones[i]["id"], "role": drones[i]["role"], "mode": "scanning",
         "battery": round(87.5 - 2.5 * f, 1), "pos": drones[i]["pos"][:]}
        for i in range(n)
    ])
    add_phase("TRACKING_TARGETS", 18, lambda f: [
        {"id": drones[i]["id"], "role": drones[i]["role"], "mode": "tracking",
         "battery": round(85.0 - 3.0 * f, 1), "pos": drones[i]["pos"][:]}
        for i in range(n)
    ])
    add_phase("RTL_LAND", 10, lambda f: [
        {"id": drones[i]["id"], "role": drones[i]["role"], "mode": "rtl",
         "battery": round(82.0 - 10.0 * f, 1),
         "pos": [
             round(drones[i]["pos"][0] + (base_pos[i][0] - drones[i]["pos"][0]) * f, 2),
             round(drones[i]["pos"][1] + (base_pos[i][1] - drones[i]["pos"][1]) * f, 2),
             round(drones[i]["pos"][2] * (1.0 - f) + 0.15 * f, 2),
         ]}
        for i in range(n)
    ])
    return frames


class SwarmMissionController:
    """Failsafe-guarded state machine for real drone swarm execution."""

    def __init__(self, num_drones: int, battery_rtl_pct: float = 25.0, heartbeat_timeout_s: float = 3.0):
        self.num_drones = num_drones
        self.battery_rtl_pct = battery_rtl_pct
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.state = "PREFLIGHT"
        self.abort_reason = None

    def advance(self, batteries_pct: list, max_heartbeat_age_s: float = 0.2,
                uwb_rms_m: float = 0.05, targets_locked: int = 0) -> str:
        # Hard safety overrides checked every tick
        if min(batteries_pct) <= self.battery_rtl_pct:
            self.state = "RTL_LAND"
            self.abort_reason = f"low_battery({min(batteries_pct):.1f}%)"
            return self.state
        if max_heartbeat_age_s > self.heartbeat_timeout_s:
            self.state = "RTL_LAND"
            self.abort_reason = f"heartbeat_timeout({max_heartbeat_age_s:.1f}s)"
            return self.state

        if self.state == "PREFLIGHT":
            self.state = "TAKEOFF"
        elif self.state == "TAKEOFF":
            self.state = "TRANSIT_TO_RING"
        elif self.state == "TRANSIT_TO_RING":
            self.state = "PERCHING"
        elif self.state == "PERCHING":
            self.state = "CALIBRATING_UWB"
        elif self.state == "CALIBRATING_UWB":
            if uwb_rms_m <= 0.15:
                self.state = "SCANNING_RF"
        elif self.state == "SCANNING_RF":
            if targets_locked > 0:
                self.state = "TRACKING_TARGETS"
        elif self.state == "RTL_LAND":
            self.state = "COMPLETE"
        return self.state


def export_px4_mission_json(drones: list, launch_lat: float = 33.6844, launch_lon: float = 73.0479) -> dict:
    """Export relative-meter perch ring into WGS84 waypoints ready for PX4 / MAVSDK."""
    # Equirectangular local-tangent approximation (valid for < 5 km missions)
    m_per_deg_lat = 111_132.92
    m_per_deg_lon = 111_412.84 * math.cos(math.radians(launch_lat))
    vehicles = []
    for idx, d in enumerate(drones):
        x, y, z = d["pos"]
        cruise = round(6.0 + idx * 0.65, 2)
        lat = launch_lat + y / m_per_deg_lat
        lon = launch_lon + x / m_per_deg_lon
        vehicles.append({
            "drone_id": d["id"],
            "role": d["role"],
            "waypoints": [
                {"action": "TAKEOFF", "alt_rel_m": cruise},
                {"action": "NAV_WAYPOINT", "lat": round(lat, 7), "lon": round(lon, 7), "alt_rel_m": cruise},
                {"action": "PERCH_DESCEND", "lat": round(lat, 7), "lon": round(lon, 7), "alt_rel_m": z},
                {"action": "ENABLE_CSI_SCAN", "hold_s": 120},
                {"action": "RTL", "alt_rel_m": cruise},
            ],
        })
    return {
        "schema": "aerorf_px4_mission_v1",
        "origin_lat_lon": [launch_lat, launch_lon],
        "vehicles": vehicles,
    }
