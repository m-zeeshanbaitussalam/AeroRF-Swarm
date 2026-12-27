"""Vital-sign & micro-Doppler CSI DSP (breathing 0.1-0.5 Hz & heart rate 0.8-2.0 Hz)."""
import math
import random


def synthesize_csi_phase_series(
    duration_s: float = 20.0,
    fs_hz: float = 20.0,
    breath_bpm: float = 16.0,
    heart_bpm: float = 72.0,
    freq_ghz: float = 5.2,
    noise_rad: float = 0.04,
    seed: int = 42,
) -> tuple:
    """Simulate unwrapped CSI phase modulated by chest displacement (4mm breath, 0.45mm cardiac)."""
    rng = random.Random(seed)
    lam = 299_792_458.0 / (freq_ghz * 1e9)
    n = int(round(duration_s * fs_hz))
    f_b = breath_bpm / 60.0
    f_h = heart_bpm / 60.0

    # Two-way phase modulation Δφ = 4π·Δd / λ
    breath_amp_rad = (4.0 * math.pi * 0.0040) / lam
    heart_amp_rad = (4.0 * math.pi * 0.00045) / lam
    times, phases = [], []
    for k in range(n):
        t = k / fs_hz
        drift = 0.15 * math.sin(2.0 * math.pi * 0.02 * t)  # Slow temperature/oscillator drift
        sig = (
            breath_amp_rad * math.sin(2.0 * math.pi * f_b * t)
            + heart_amp_rad * math.sin(2.0 * math.pi * f_h * t + 0.4)
            + drift
            + rng.gauss(0.0, noise_rad)
        )
        times.append(round(t, 4))
        phases.append(round(sig, 5))
    return times, phases


def _detrend_and_hann(samples: list) -> list:
    n = len(samples)
    if n < 4:
        return samples[:]
    mean = sum(samples) / n
    # Remove linear slope + DC
    half = (n - 1) / 2.0
    num = sum((i - half) * (samples[i] - mean) for i in range(n))
    den = sum((i - half) ** 2 for i in range(n)) or 1.0
    slope = num / den
    out = []
    for i, x in enumerate(samples):
        lin = mean + slope * (i - half)
        win = 0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1))
        out.append((x - lin) * win)
    return out


def _goertzel_power(samples: list, fs_hz: float, freq_hz: float) -> float:
    n = len(samples)
    omega = 2.0 * math.pi * freq_hz / fs_hz
    coeff = 2.0 * math.cos(omega)
    s1 = s2 = 0.0
    for x in samples:
        s0 = x + coeff * s1 - s2
        s2, s1 = s1, s0
    power = s1 * s1 + s2 * s2 - coeff * s1 * s2
    return max(0.0, power) / max(1.0, (n * n) / 4.0)


def _peak_in_band(samples: list, fs_hz: float, f_min: float, f_max: float, step_hz: float = 0.005) -> tuple:
    freqs, powers = [], []
    f = f_min
    while f <= f_max + 1e-9:
        p = _goertzel_power(samples, fs_hz, f)
        freqs.append(f)
        powers.append(p)
        f += step_hz
    best_i = max(range(len(powers)), key=lambda i: powers[i])
    peak_f = freqs[best_i]
    peak_p = powers[best_i]
    median_p = sorted(powers)[len(powers) // 2] or 1e-12
    snr_db = 10.0 * math.log10(max(peak_p, 1e-12) / median_p)
    return peak_f, peak_p, snr_db, freqs, powers


def _subtract_tone(samples: list, fs_hz: float, freq_hz: float) -> list:
    """Least-squares notch subtraction of dominant breathing tone so cardiac band is clear."""
    n = len(samples)
    cs = [math.cos(2.0 * math.pi * freq_hz * i / fs_hz) for i in range(n)]
    sn = [math.sin(2.0 * math.pi * freq_hz * i / fs_hz) for i in range(n)]
    cc = sum(c * c for c in cs) or 1.0
    ss = sum(s * s for s in sn) or 1.0
    a = sum(x * c for x, c in zip(samples, cs)) / cc
    b = sum(x * s for x, s in zip(samples, sn)) / ss
    return [x - a * c - b * s for x, c, s in zip(samples, cs, sn)]


def estimate_vitals(phase_samples: list, fs_hz: float = 20.0) -> dict:
    """Estimate breathing BPM (6-30) and heart BPM (48-120) from unwrapped CSI phase."""
    if len(phase_samples) < int(fs_hz * 6):
        raise ValueError("Need at least 6 seconds of CSI phase samples for vital estimation.")
    clean = _detrend_and_hann(phase_samples)

    bf, bp, b_snr, b_freqs, b_pows = _peak_in_band(clean, fs_hz, 0.10, 0.50, step_hz=0.005)
    # Remove dominant breathing tone + its 2nd/3rd harmonics before searching cardiac band
    no_breath = _subtract_tone(clean, fs_hz, bf)
    no_breath = _subtract_tone(no_breath, fs_hz, 2.0 * bf)
    no_breath = _subtract_tone(no_breath, fs_hz, 3.0 * bf)

    hf, hp, h_snr, h_freqs, h_pows = _peak_in_band(no_breath, fs_hz, 0.80, 2.00, step_hz=0.01)

    return {
        "breath_bpm": round(bf * 60.0, 1),
        "breath_snr_db": round(b_snr, 1),
        "heart_bpm": round(hf * 60.0, 1),
        "heart_snr_db": round(h_snr, 1),
        "presence_detected": b_snr >= 6.0,
        "spectrum_breath": [[round(f * 60.0, 2), round(p, 5)] for f, p in zip(b_freqs[::2], b_pows[::2])],
        "spectrum_heart": [[round(f * 60.0, 2), round(p, 5)] for f, p in zip(h_freqs[::2], h_pows[::2])],
    }
