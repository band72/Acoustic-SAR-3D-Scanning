"""Tests with simulated captures: python -m pytest code/python/test_radar_range.py"""

import os
import re

import numpy as np
import pytest

import radar_range as rr

P = rr.read_profile(rr.DEFAULT_PROFILE)
C = rr.SPEED_OF_LIGHT / 1.0003


def capture(path, targets, frames=2, noise=40.0, seed=1):
    """Write the byte layout of TI SWRA581 figure 9: I of four receivers, then Q of four receivers."""
    rng, t = np.random.default_rng(seed), np.arange(P.samples) / P.sample_rate
    raw = np.empty((frames, P.chirps, P.samples, 8))
    for rx in range(4):
        beat = sum(a * np.exp(2j * np.pi * (P.first_sample_hz + P.slope * t) * 2 * r / C + 1j * rx) for r, a in targets)
        raw[..., rx], raw[..., rx + 4] = beat.real, beat.imag
    raw += rng.normal(0, noise, raw.shape)
    np.clip(np.round(raw), -32768, 32767).astype("<i2").tofile(path)
    return str(path)


def test_profile_reaches_100_ft_within_chip_limits():
    text = dict(re.findall(r"^([A-Z_]+)\s*=\s*([\d.]+)", open(rr.DEFAULT_PROFILE).read(), re.M))
    assert 0.9 * P.max_range(C) > 30.48 + 1
    assert float(text["START_GHZ"]) + P.slope * float(text["RAMP_END_US"]) * 1e-15 < 80.5
    assert "RfLdoBypassConfig(0x3)" in open(rr.DEFAULT_PROFILE).read()
    assert float(text["ADC_START_US"]) + P.samples / P.sample_rate * 1e6 < float(text["RAMP_END_US"])
    assert P.samples * 4 * rr.NUM_RX <= 16384
    assert abs(P.slope / 1e12 - float(text["SLOPE_MHZ_US"])) < 1e-3


@pytest.mark.parametrize("feet", [25, 50, 100])
def test_range_is_right_to_a_tenth_of_a_millimeter(tmp_path, feet):
    true = feet * 0.3048 + 0.0123
    m = rr.measure(capture(tmp_path / "a.bin", [(true, 400), (0.15, 2000), (true - 3, 300)]), P, true)
    assert len(m["ranges"]) == 2 and np.allclose(m["ranges"], true, atol=1e-4)


def test_noise_only_finds_nothing(tmp_path):
    m = rr.measure(capture(tmp_path / "a.bin", [(10, 0)]), P, 15.24)
    assert len(m["ranges"]) == 0 and m["weak"] == 2


def test_target_outside_the_window_is_not_reported(tmp_path):
    m = rr.measure(capture(tmp_path / "a.bin", [(17.0, 400)]), P, 15.24)
    assert len(m["ranges"]) == 0


def test_lost_packet_drops_only_that_frame(tmp_path):
    path = capture(tmp_path / "a.bin", [(15.24, 400)], frames=3)
    data = np.memmap(path, dtype="<i2", mode="r+")
    data[P.frame_bytes // 2 + 5000: P.frame_bytes // 2 + 5000 + 728] = 0
    data.flush()
    m = rr.measure(path, P, 15.24)
    assert m["lost"] == 1 and len(m["ranges"]) == 2


def test_wrong_size_and_distance_are_refused(tmp_path):
    path = tmp_path / "a.bin"
    path.write_bytes(b"\0" * (P.frame_bytes + 10))
    with pytest.raises(ValueError, match="whole number"):
        rr.measure(str(path), P, 15.24)
    with pytest.raises(ValueError, match="outside"):
        rr.measure(capture(path, [(15, 400)], 1), P, 60)


def test_command_line_saves_a_check_point(tmp_path, capsys):
    path, csv = capture(tmp_path / "bench_50ft.bin", [(15.25, 400)], frames=30), tmp_path / "c.csv"
    args = [path, "--distance-ft", "50", "--offset-mm", "8", "--scene", "park", "--checkpoints", str(csv)]
    assert rr.main(args) == 0 and rr.main(args) == 0
    assert "+2.0 mm" in capsys.readouterr().out
    lines = csv.read_text().splitlines()
    assert lines[0] == rr.HEADER and len(lines) == 3
    assert lines[1].split(",")[10:12] == ["15.2400", "15.2420"] and len(lines[1].split(",")) == 13
    csv.write_text("other,header\n")
    assert rr.main(args) == 2 and csv.read_text() == "other,header\n"


def test_too_few_frames_are_not_saved(tmp_path):
    csv = tmp_path / "c.csv"
    assert rr.main([capture(tmp_path / "a.bin", [(15.24, 400)]), "--distance", "15.24", "--scene", "park", "--checkpoints", str(csv)]) == 1
    assert not csv.exists()


def test_header_matches_the_simulator():
    path = os.path.join(os.path.dirname(rr.DEFAULT_PROFILE), "realistic_environments", "measured_checkpoints.csv")
    assert open(path).readline().strip() == rr.HEADER
