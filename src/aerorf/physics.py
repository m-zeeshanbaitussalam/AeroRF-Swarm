"""First-principles RF physics, wall-penetration & link-budget calculator."""
import math

C_LIGHT = 299_792_458.0  # m/s

WALL_MATERIALS = {
    "free_space": {"label": "Line of Sight", "loss_2_4ghz_db": 0.0, "loss_5ghz_db": 0.0, "loss_60ghz_db": 0.0},
    "drywall": {"label": "Drywall / Gypsum", "loss_2_4ghz_db": 2.5, "loss_5ghz_db": 4.0, "loss_60ghz_db": 10.0},
    "wood": {"label": "Plywood / Wood Door", "loss_2_4ghz_db": 3.5, "loss_5ghz_db": 6.0, "loss_60ghz_db": 14.0},
    "brick": {"label": "Single Brick Wall", "loss_2_4ghz_db": 8.0, "loss_5ghz_db": 13.0, "loss_60ghz_db": 32.0},
    "concrete": {"label": "Concrete Block", "loss_2_4ghz_db": 15.0, "loss_5ghz_db": 24.0, "loss_60ghz_db": 45.0},
    "rebar_concrete": {"label": "Reinforced Concrete", "loss_2_4ghz_db": 24.0, "loss_5ghz_db": 38.0, "loss_60ghz_db": 65.0},
}


def estimate_wall_loss_db(material: str, freq_ghz: float, two_way: bool = True) -> float:
    mat = WALL_MATERIALS.get(material, WALL_MATERIALS["free_space"])
    if freq_ghz < 3.5:
        loss = mat["loss_2_4ghz_db"]
    elif freq_ghz < 20.0:
        loss = mat["loss_5ghz_db"]
    else:
        loss = mat["loss_60ghz_db"]
    return round(loss * (2.0 if two_way else 1.0), 1)


def compute_link_budget(
    freq_ghz: float = 5.2,
    bandwidth_mhz: float = 80.0,
    range_m: float = 12.0,
    wall_material: str = "drywall",
    tx_power_dbm: float = 20.0,
    tx_gain_dbi: float = 2.0,
    rx_gain_dbi: float = 2.0,
    noise_figure_db: float = 6.0,
    rcs_dbsm: float = 0.0,  # ~1 m^2 human torso baseline
) -> dict:
    """Compute realistic bistatic radar/CSI link SNR & feasibility margin."""
    freq_hz = freq_ghz * 1e9
    lam = C_LIGHT / freq_hz
    # One-way FSPL (use 2-way bistatic radar approximation with human RCS)
    r = max(0.5, range_m)
    pr_dbm = (
        tx_power_dbm + tx_gain_dbi + rx_gain_dbi + rcs_dbsm
        + 20.0 * math.log10(lam)
        - 30.0 * math.log10(4.0 * math.pi)
        - 40.0 * math.log10(r)
        - estimate_wall_loss_db(wall_material, freq_ghz, two_way=True)
    )
    noise_dbm = -174.0 + 10.0 * math.log10(bandwidth_mhz * 1e6) + noise_figure_db
    snr_db = pr_dbm - noise_dbm
    # Solve max range for 10 dB usable SNR margin (40*log10 scaling)
    margin_db = snr_db - 10.0
    max_range_m = r * (10.0 ** (margin_db / 40.0))
    return {
        "rx_power_dbm": round(pr_dbm, 1),
        "noise_floor_dbm": round(noise_dbm, 1),
        "snr_db": round(snr_db, 1),
        "max_usable_range_10db_m": round(max(0.0, max_range_m), 1),
        "feasible": snr_db >= 10.0,
    }


def compute_rf_physics(freq_ghz: float = 5.2, bandwidth_mhz: float = 80.0, range_m: float = 12.0,
                       vibration_mm: float = 15.0, wall_material: str = "drywall") -> dict:
    """Compute wavelength, range resolution, Fresnel radius, FSPL, wall loss, link budget & vib error."""
    freq_hz = freq_ghz * 1e9
    bw_hz = bandwidth_mhz * 1e6
    lam = C_LIGHT / freq_hz
    range_res_m = C_LIGHT / (2.0 * bw_hz)
    fresnel_r_m = math.sqrt(lam * range_m / 4.0)
    fspl_db = 20.0 * math.log10(range_m) + 20.0 * math.log10(freq_hz) - 147.55
    wall_loss_2way = estimate_wall_loss_db(wall_material, freq_ghz, two_way=True)
    vib_m = vibration_mm / 1000.0
    phase_err_deg = math.degrees(4.0 * math.pi * vib_m / lam)
    cross_range_cm = (lam * range_m / 10.0) * 100.0
    tx_dbm = 20.0 if freq_ghz < 20.0 else 12.0
    tx_gain = 2.0 if freq_ghz < 20.0 else 10.0
    lb = compute_link_budget(
        freq_ghz=freq_ghz,
        bandwidth_mhz=bandwidth_mhz,
        range_m=range_m,
        wall_material=wall_material,
        tx_power_dbm=tx_dbm,
        tx_gain_dbi=tx_gain,
        rx_gain_dbi=tx_gain,
    )
    return {
        "freq_ghz": freq_ghz,
        "bandwidth_mhz": bandwidth_mhz,
        "wavelength_cm": round(lam * 100.0, 2),
        "range_resolution_m": round(range_res_m, 3),
        "midpoint_fresnel_radius_m": round(fresnel_r_m, 3),
        "fspl_one_way_db": round(fspl_db, 2),
        "wall_material": wall_material,
        "wall_loss_two_way_db": wall_loss_2way,
        "vibration_mm": vibration_mm,
        "vibration_phase_error_deg": round(phase_err_deg, 1),
        "phase_coherent_airborne": phase_err_deg < 30.0,
        "approx_cross_range_res_10m_ring_cm": round(cross_range_cm, 1),
        "link_budget": lb,
    }
