"""Visuo-Acoustic 3DGS-SLAM & mmWave SAR Wave-Physics Module.

Implements the governing equations from:
  - paper/papers/unified_100ft_acoustic_visual_3dgs_slam_v2.pdf
  - paper/papers/acoustic_visual_sync_paper.pdf
  - paper/papers/Wave_Space_Acoustic_Civil_Surveying_Complete_Monograph.pdf
  - paper/hardware/DIY_mmWave_SAR_LevelSet_Mapping_Package.pdf
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple


@dataclass(frozen=True)
class AcousticArrayConfig:
    """Configuration for the 18-24 kHz 16-element near-ultrasonic phased array."""

    carrier_hz: float = 21_000.0
    bandwidth_hz: float = 6_000.0
    pulse_duration_s: float = 0.015
    num_rx_elements: int = 16
    beamwidth_deg: float = 10.0
    source_level_db: float = 115.0
    target_strength_db: float = -10.0
    noise_level_db: float = 45.0


def speed_of_sound(temp_c: float) -> float:
    """Return adiabatic speed of sound in air (m/s) at temperature temp_c."""
    return 331.3 * math.sqrt(1.0 + temp_c / 273.15)


def iso9613_absorption_db_per_m(
    freq_hz: float, rh_pct: float = 50.0, temp_c: float = 20.0, pressure_kpa: float = 101.325
) -> float:
    """Return the ISO 9613-1:1993 pure-tone atmospheric absorption coefficient (dB/m).

    The standard tabulates 50 Hz to 10 kHz; its equations also cover ultrasonic frequencies.
    """
    t = temp_c + 273.15
    tr = t / 293.15
    pr = pressure_kpa / 101.325
    # Molar concentration of water vapour (%)
    h = rh_pct * 10.0 ** (-6.8346 * (273.16 / t) ** 1.261 + 4.6151) / pr
    # Relaxation frequencies of oxygen and nitrogen (Hz)
    fr_o = pr * (24.0 + 4.04e4 * h * (0.02 + h) / (0.391 + h))
    fr_n = pr * tr**-0.5 * (9.0 + 280.0 * h * math.exp(-4.170 * (tr ** (-1.0 / 3.0) - 1.0)))
    classical = 1.84e-11 / pr * math.sqrt(tr)
    oxygen = 0.01275 * math.exp(-2239.1 / t) / (fr_o + freq_hz**2 / fr_o)
    nitrogen = 0.1068 * math.exp(-3352.0 / t) / (fr_n + freq_hz**2 / fr_n)
    return 8.686 * freq_hz**2 * (classical + tr**-2.5 * (oxygen + nitrogen))


def link_budget_100ft(
    range_m: float = 30.48,
    temp_c: float = 20.0,
    rh_pct: float = 50.0,
    cfg: AcousticArrayConfig = AcousticArrayConfig(),
    point_target_ref: bool = True,
) -> Dict[str, float]:
    """Compute 100 ft round-trip ToF, range resolution, processing gain, and SNR."""
    c0 = speed_of_sound(temp_c)
    tof_s = (2.0 * range_m) / c0
    delta_r_m = c0 / (2.0 * cfg.bandwidth_hz)
    sigma_x_m = delta_r_m / 2.355

    alpha = iso9613_absorption_db_per_m(cfg.carrier_hz, rh_pct, temp_c)
    tl_sp = 40.0 * math.log10(range_m) if point_target_ref else 20.0 * math.log10(2.0 * range_m)
    tl_abs = alpha * (2.0 * range_m)

    g_pc = 10.0 * math.log10(cfg.bandwidth_hz * cfg.pulse_duration_s)
    g_bf = 10.0 * math.log10(cfg.num_rx_elements)

    snr_raw = cfg.source_level_db - tl_sp - tl_abs + cfg.target_strength_db - cfg.noise_level_db
    snr_out = snr_raw + g_pc + g_bf

    return {
        "c0_m_s": c0,
        "tof_ms": tof_s * 1000.0,
        "delta_r_cm": delta_r_m * 100.0,
        "sigma_x_cm": sigma_x_m * 100.0,
        "tl_sp_db": tl_sp,
        "tl_abs_db": tl_abs,
        "g_pc_db": g_pc,
        "g_bf_db": g_bf,
        "snr_raw_db": snr_raw,
        "snr_out_db": snr_out,
    }


def motion_distortion_bias_cm(velocity_m_s: float, tof_s: float) -> Tuple[float, float]:
    """Return (total_shift_cm, systematic_midpoint_bias_cm) without Ttx/Trx spline."""
    shift_cm = velocity_m_s * tof_s * 100.0
    return shift_cm, shift_cm / 2.0


def doppler_shift_hz(v_radial_m_s: float, carrier_hz: float = 21_000.0, temp_c: float = 20.0) -> float:
    """Return carrier Doppler shift (Hz); |df| > 25 Hz routes to 4D Dynamic Gaussians."""
    c0 = speed_of_sound(temp_c)
    return (2.0 * v_radial_m_s * carrier_hz) / c0


def nlos_hidden_depth_m(t_nlos_s: float, d_wall1_m: float, temp_c: float = 20.0) -> float:
    """Unfold 2nd-bounce NLOS echo time into hidden around-the-corner depth (m)."""
    c0 = speed_of_sound(temp_c)
    return (c0 * t_nlos_s) / 2.0 - d_wall1_m


def thermal_tomography(d_vis_m: float, t_meas_s: float) -> Dict[str, float]:
    """Invert path-integrated effective sound speed and temperature from d_vis vs ToF."""
    c_eff = (2.0 * d_vis_m) / t_meas_s
    t_eff_c = 273.15 * ((c_eff / 331.3) ** 2 - 1.0)
    return {"c_eff_m_s": c_eff, "t_eff_c": t_eff_c}


def mmwave_sar_resolution_cm(
    range_m: float = 30.48,
    bandwidth_hz: float = 4.0e9,
    center_freq_hz: float = 79.0e9,
    aperture_m: float = 4.0,
) -> Dict[str, float]:
    """Compute 77-81 GHz mmWave SAR range and cross-range resolution (cm)."""
    c_em = 3.0e8
    lam = c_em / center_freq_hz
    d_r_cm = (c_em / (2.0 * bandwidth_hz)) * 100.0
    d_x_cm = ((lam * range_m) / (2.0 * aperture_m)) * 100.0
    return {"range_res_cm": d_r_cm, "cross_range_cm": d_x_cm}


if __name__ == "__main__":
    lb = link_budget_100ft()
    print("100 ft Link Budget:", {k: round(v, 2) for k, v in lb.items()})
    shift, bias = motion_distortion_bias_cm(1.50, lb["tof_ms"] / 1000.0)
    print(f"Motion Shift: {shift:.2f} cm | Midpoint Bias: {bias:.2f} cm")
    print(f"Doppler @ 1.8 m/s: +{doppler_shift_hz(1.80):.2f} Hz")
    print(f"NLOS Hidden Depth: {nlos_hidden_depth_m(0.085, 8.00):.2f} m")
    print("Thermal Tomography:", {k: round(v, 2) for k, v in thermal_tomography(30.48, 0.17605).items()})
    print("79 GHz SAR Res:", {k: round(v, 2) for k, v in mmwave_sar_resolution_cm().items()})
