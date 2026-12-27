"""Measure the range to a reflector from an AWR2243 + DCA1000 raw capture.

Example, for a reflector taped at 50 ft:

    python radar_range.py bench_50ft.bin --distance-ft 50

Add --scene park --checkpoints FILE to append the result to
measured_checkpoints.csv, which the simulation pages compare with their own.

The file must be the packet-ordered capture written by mmWave Studio. Layout
(TI SWRA581, figure 9): for each sample, I of RX0-RX3, then Q of RX0-RX3, int16.
"""

from __future__ import annotations

import argparse
import datetime
import os
import re
import sys
from dataclasses import dataclass

import numpy as np

SPEED_OF_LIGHT = 299_792_458.0
SLOPE_STEP = 3.6e9 * 900 / 2**26 * 1e6  # Hz/s; the chip rounds the slope to this step
NUM_RX = 4
LOST_RUN = 40  # this many all-zero samples in a row marks a lost packet (91 samples)
MIN_FRAMES = 30
HEADER = "scene,date,sensor,point_id,ref_x_m,ref_y_m,ref_z_m,meas_x_m,meas_y_m,meas_z_m,ref_range_m,meas_range_m,notes"
DEFAULT_PROFILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "simulations", "awr2243_100ft_bench.lua")


@dataclass(frozen=True)
class Profile:
    """Chirp and frame settings, with the slope as the chip applies it."""

    slope: float  # Hz/s
    sample_rate: float  # Hz
    samples: int
    chirps: int
    first_sample_hz: float  # transmit frequency when sampling starts

    @property
    def frame_bytes(self) -> int:
        return self.chirps * self.samples * NUM_RX * 2 * 2

    def max_range(self, c: float) -> float:
        return self.sample_rate * c / (2 * self.slope)

    def resolution(self, c: float) -> float:
        return c * self.sample_rate / (2 * self.slope * self.samples)


def read_profile(path: str) -> Profile:
    """Read the "NAME = number" lines of the Lua script used for the capture."""
    with open(path, encoding="utf-8") as f:
        values = dict(re.findall(r"^([A-Z_]+)\s*=\s*([\d.]+)", f.read(), re.M))
    missing = {"SLOPE_MHZ_US", "SAMPLE_KSPS", "ADC_SAMPLES", "CHIRPS", "START_GHZ", "ADC_START_US"} - values.keys()
    if missing:
        raise ValueError(f"{path} does not set {', '.join(sorted(missing))}")
    slope = round(float(values["SLOPE_MHZ_US"]) * 1e12 / SLOPE_STEP) * SLOPE_STEP
    return Profile(slope, float(values["SAMPLE_KSPS"]) * 1e3, int(values["ADC_SAMPLES"]), int(values["CHIRPS"]),
                   float(values["START_GHZ"]) * 1e9 + slope * float(values["ADC_START_US"]) * 1e-6)


def open_capture(path: str, p: Profile) -> np.ndarray:
    """Return int16 data shaped (frame, chirp, sample, I/Q, receiver)."""
    size = os.path.getsize(path)
    if size == 0:
        raise ValueError("the capture is empty: check the Ethernet link and switch SW2.3 on the DCA1000")
    if size % p.frame_bytes:
        raise ValueError(
            f"the capture holds {size / p.frame_bytes:.2f} frames, not a whole number. Either it does not match the "
            "profile, recording stopped early, or it is the raw packet file (…_Raw_0.bin) instead of the ordered one")
    return np.memmap(path, dtype="<i2", mode="r").reshape(-1, p.chirps, p.samples, 2, NUM_RX)


def has_lost_packet(frame: np.ndarray) -> bool:
    """Lost packets are filled with zeros, on every receiver at once."""
    zero = ~frame.reshape(-1, 2 * NUM_RX).any(axis=1)
    edges = np.flatnonzero(np.diff(np.concatenate(([0], zero.astype(np.int8), [0]))))
    return bool(len(edges) and (edges[1::2] - edges[::2]).max() >= LOST_RUN)


def spectrum(frame: np.ndarray, p: Profile, pad: int = 8) -> np.ndarray:
    """Power against range: average the chirps, window, FFT, then add the receivers."""
    mean = frame.mean(axis=0, dtype=np.float64)  # the scene is static, so chirps add coherently
    signal = (mean[:, 0] + 1j * mean[:, 1]) * np.hanning(p.samples)[:, None]
    return (np.abs(np.fft.fft(signal, p.samples * pad, axis=0)) ** 2).sum(axis=1)


def find_peak(power: np.ndarray, ranges: np.ndarray, near: float, far: float) -> tuple[float, float]:
    """Return (range in m, SNR in dB) of the strongest peak from near to far, or NaN if there is none."""
    lo, hi = np.searchsorted(ranges, [near, far])
    i = lo + int(np.argmax(power[lo:hi]))
    if i in (lo, hi - 1):  # still rising at the edge: the peak lies outside
        return float("nan"), float("nan")
    a, b, c = np.log(power[i - 1:i + 2])
    snr = 10 * np.log10(power[i] / np.median(power))
    return ranges[i] + 0.5 * (a - c) / (a - 2 * b + c) * (ranges[1] - ranges[0]), snr


def measure(path: str, p: Profile, distance: float | None, window: float = 1.0, n_air: float = 1.0003, min_snr: float = 15.0) -> dict:
    """Measure the range in every frame."""
    c = SPEED_OF_LIGHT / n_air
    data, total, ranges = open_capture(path, p), None, None
    limit = 0.95 * p.max_range(c)
    if distance is not None and not (window < distance < limit - window):
        raise ValueError(f"distance {distance:.2f} m is outside this profile's {window:.1f} to {limit - window:.1f} m")
    near, far = (1.0, limit) if distance is None else (distance - window, distance + window)
    found, snrs, lost, weak = [], [], 0, 0
    for frame in data:
        if has_lost_packet(frame):
            lost += 1
            continue
        power = spectrum(frame, p)
        if ranges is None:
            ranges = np.arange(len(power)) * p.max_range(c) / len(power)
        r, snr = find_peak(power, ranges, near, far)
        if not snr >= min_snr:
            weak += 1
            continue
        total = power if total is None else total + power
        found.append(r)
        snrs.append(snr)
    out = {"frames": len(data), "lost": lost, "weak": weak, "ranges": np.array(found), "snr_db": float(np.median(snrs)) if snrs else float("nan"), "strongest_m": float("nan")}
    if found:
        out["strongest_m"] = find_peak(total, ranges, 1.0, limit)[0]
        out["spectrum"] = (ranges, 10 * np.log10(total / total.max()))
    return out


def add_checkpoint(path: str, scene: str, point: str, true: float, measured: float, notes: str) -> None:
    """Append one range-only row in the simulator's check-point format."""
    text = ""
    if os.path.exists(path):
        with open(path, encoding="utf-8-sig") as f:
            text = f.read()
    if text.strip() and text.splitlines()[0].strip() != HEADER:
        raise ValueError(f"{path} does not have the expected header")
    row = ",".join([scene, datetime.date.today().isoformat(), "radar", re.sub(r"[,\r\n]", " ", point), *[""] * 6, f"{true:.4f}", f"{measured:.4f}", notes])
    with open(path, "a", encoding="utf-8") as f:
        f.write(("" if text.strip() else HEADER + "\n") + ("\n" if text and not text.endswith("\n") else "") + row + "\n")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Measure the range to a reflector from an AWR2243 + DCA1000 capture.")
    ap.add_argument("capture", help="packet-ordered .bin file from mmWave Studio")
    d = ap.add_mutually_exclusive_group()
    d.add_argument("--distance", type=float, metavar="M", help="true distance in meters, from tape or total station")
    d.add_argument("--distance-ft", type=float, metavar="FT", help="true distance in feet")
    ap.add_argument("--window", type=float, default=1.0, metavar="M", help="search this far either side of the true distance (default 1)")
    ap.add_argument("--offset-mm", type=float, default=0.0, help="constant radar delay to subtract, measured at a different distance")
    ap.add_argument("--n-air", type=float, default=1.0003, help="refractive index of air (default 1.0003)")
    ap.add_argument("--profile", default=DEFAULT_PROFILE, help="Lua script used for the capture")
    ap.add_argument("--checkpoints", metavar="CSV", help="append the result to this check-point file")
    ap.add_argument("--scene", choices=["forest", "park", "city", "office"], help="simulated scene to compare with")
    ap.add_argument("--point-id", help="name of this check point (default: capture file name)")
    ap.add_argument("--plot", metavar="PNG", help="save the range profile as an image")
    a = ap.parse_args(argv)
    true = a.distance_ft * 0.3048 if a.distance_ft is not None else a.distance
    if a.checkpoints and (true is None or not a.scene):
        ap.error("--checkpoints needs --scene and a true distance")
    try:
        p = read_profile(a.profile)
        c = SPEED_OF_LIGHT / a.n_air
        m = measure(a.capture, p, true, a.window, a.n_air)
        print(f"Profile: {p.resolution(c) * 100:.1f} cm resolution, {p.max_range(c):.1f} m maximum range")
        print(f"Frames:  {len(m['ranges'])} used of {m['frames']} ({m['lost']} with lost packets, {m['weak']} without a clear peak)")
        if not len(m["ranges"]):
            print("No reflector found. Check the distance, the aim and the reflector.")
            return 1
        r = m["ranges"] - a.offset_mm / 1000
        mean, sd = float(r.mean()), float(r.std(ddof=1)) if len(r) > 1 else float("nan")
        print(f"Range:   {mean:.4f} m ({mean / 0.3048:.3f} ft), spread {sd * 1000:.2f} mm, signal {m['snr_db']:.0f} dB above noise")
        if true is not None:
            print(f"Error:   {(mean - true) * 1000:+.1f} mm against {true:.4f} m")
            if abs(m["strongest_m"] - a.offset_mm / 1000 - mean) > 2 * p.resolution(c):
                print(f"Note:    a stronger echo sits at {m['strongest_m']:.2f} m; make sure the right target was measured")
        if a.plot:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(9, 4))
            ax.plot(*m["spectrum"], lw=0.8)
            ax.axvline(mean + a.offset_mm / 1000, color="tab:orange", lw=0.8)
            ax.set(xlabel="Range (m)", ylabel="Power (dB)", title=os.path.basename(a.capture), ylim=(-100, 3))
            fig.savefig(a.plot, dpi=150, bbox_inches="tight")
        if a.checkpoints:
            if len(r) < MIN_FRAMES:
                print(f"Not saved: a check point needs at least {MIN_FRAMES} good frames.")
                return 1
            point = a.point_id or os.path.splitext(os.path.basename(a.capture))[0]
            add_checkpoint(a.checkpoints, a.scene, point, true, mean, f"mean of {len(r)} frames; spread {sd * 1000:.2f} mm; offset {a.offset_mm:g} mm")
            print(f"Saved to {a.checkpoints}")
    except (OSError, ValueError) as e:
        print(f"Error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
