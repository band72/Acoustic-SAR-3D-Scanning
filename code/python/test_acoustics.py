"""Atmospheric absorption and 100 ft link budget: python -m pytest code/python/test_acoustics.py"""

import pytest

from visuo_acoustic_3dgs_physics import iso9613_absorption_db_per_m as absorption
from visuo_acoustic_3dgs_physics import link_budget_100ft


# ISO 9613-2:1996 table 2, calculated with ISO 9613-1: (temp C, RH %) -> dB/km at the 1, 2, 4 and 8 kHz bands
@pytest.mark.parametrize("temp_c, rh, table", [
    (10, 70, (3.7, 9.7, 32.8, 117)),
    (20, 70, (5.0, 9.0, 22.9, 76.6)),
    (30, 70, (7.4, 12.7, 23.1, 59.3)),
    (15, 20, (8.2, 28.2, 88.8, 202)),
    (15, 50, (4.2, 10.8, 36.2, 129)),
    (15, 80, (4.1, 8.3, 23.7, 82.8)),
])
def test_published_table(temp_c, rh, table):
    # The standard uses exact midband frequencies: 1000, 1995.3, 3981.1 and 7943.3 Hz.
    # 0.06 allows for the table's rounding to 0.1 dB/km (4.151 is printed as 4.1).
    got = [1000 * absorption(1000 * 10 ** (0.3 * k), rh, temp_c) for k in range(4)]
    assert got == pytest.approx(table, rel=0.005, abs=0.06)


# Measured in air at 294.3 K and 49.8 % RH: NASA CR-2760 (1977), page 151
@pytest.mark.parametrize("freq_hz, measured", [(10e3, 0.1449), (21e3, 0.5408), (25e3, 0.7208), (40e3, 1.4072)])
def test_ultrasonic_measurements(freq_hz, measured):
    assert absorption(freq_hz, 49.8, 294.3 - 273.15) == pytest.approx(measured, rel=0.10)


def test_defaults_are_20c_50pct_one_atmosphere():
    assert absorption(21e3) == absorption(21e3, 50.0, 20.0, 101.325) == pytest.approx(0.5654, abs=1e-4)


def test_humidity_and_temperature_are_not_monotonic():
    # At 21 kHz and 20 C absorption peaks near 33 % RH; at 50 % RH it peaks between 0 and 40 C.
    assert absorption(21e3, 10) < absorption(21e3, 33) > absorption(21e3, 80)
    assert absorption(21e3, 50, 0) < absorption(21e3, 50, 17) > absorption(21e3, 50, 40)


def test_pressure_scaling():
    # At a fixed water vapour fraction, absorption / pressure depends only on frequency / pressure.
    assert absorption(42e3, 80, 20, 202.65) == pytest.approx(2 * absorption(21e3, 40, 20, 101.325))


def test_100ft_budget_is_negative():
    lb = link_budget_100ft()
    assert lb["tl_abs_db"] == pytest.approx(34.46, abs=0.01)
    assert lb["snr_raw_db"] == pytest.approx(-33.82, abs=0.01)
    assert lb["snr_out_db"] == pytest.approx(-2.24, abs=0.01)
    # The budget reaches 0 dB at 29.17 m (95.7 ft).
    assert link_budget_100ft(29.1)["snr_out_db"] > 0 > link_budget_100ft(29.2)["snr_out_db"]


def test_budget_uses_temperature():
    lb = link_budget_100ft(temp_c=0.0)
    assert lb["tl_abs_db"] == pytest.approx(absorption(21e3, 50.0, 0.0) * 60.96)
