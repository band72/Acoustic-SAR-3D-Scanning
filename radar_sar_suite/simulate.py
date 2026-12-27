"""Simulated slider recordings, written in the radar's own file format.

Each file gets a .json next to it that marks it as simulated and holds the true target positions.
"""

from __future__ import annotations

import json
import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.fft import next_fast_len

from .core import C, MARK, NUM_RX, WORKERS, Profile, even_track, rx_offsets

SCENES = {
    "reflectors": "Corner reflectors on open ground",
    "pairs": "Pairs of reflectors, closer and closer together",
    "yard": "Wall, fence posts and a parked car's outline",
}


def build_scene(name: str, rng: np.random.Generator) -> tuple[np.ndarray, list[dict]]:
    """Return scatterers (x, y, z, amplitude) and the surveyed targets among them."""
    ground = np.column_stack([rng.uniform(-3, 3, 250), rng.uniform(1.5, 9, 250), np.full(250, -1.0), rng.rayleigh(0.02, 250)])
    if name == "reflectors":
        spots = [(-1.2, 3.0, -0.5), (0.0, 4.0, -0.5), (1.1, 5.0, -0.3), (-0.6, 6.2, 0.0), (0.8, 7.5, -0.5)]
        labels = [f"Reflector {i + 1}" for i in range(5)]
        extra = []
    elif name == "pairs":
        spots, labels, extra = [], [], []
        for i, gap in enumerate((0.10, 0.05, 0.025)):
            for side in (-1, 1):
                spots.append((-0.9 + 0.9 * i + side * gap / 2, 4.0, 0.0))
                labels.append(f"{gap * 100:g} cm pair, {'left' if side < 0 else 'right'}")
    elif name == "yard":
        spots = [(x, 4.0, 0.0) for x in (-1.5, -0.5, 0.5, 1.5)]
        labels = [f"Post {i + 1}" for i in range(4)]
        wall = [(x, 7.0 + rng.normal(0, 0.002), 0.0, 0.12) for x in np.arange(-2, 2, 0.02)]
        car = [(x, 5.2, 0.0, 0.10) for x in np.arange(-0.4, 1.2, 0.02)] + [(-0.4, y, 0.0, 0.10) for y in np.arange(5.2, 6.4, 0.03)]
        extra = wall + car
    else:
        raise ValueError(f"unknown scene {name}")
    main = np.array([(*s, 1.0) for s in spots])
    targets = [{"name": n, "x": s[0], "y": s[1], "z": s[2]} for n, s in zip(labels, spots)]
    return np.vstack([main, ground] + ([np.array(extra)] if extra else [])), targets


def motion_error(frames: int, size_m: float, rng: np.random.Generator) -> np.ndarray:
    """Slow wander plus vibration toward and away from the scene, with the given RMS."""
    if size_m <= 0:
        return np.zeros(frames)
    t = np.linspace(0, 1, frames)
    e = sum(rng.normal() / k * np.sin(2 * np.pi * k * t + rng.uniform(0, 6.28)) for k in range(1, 7))
    e += 0.1 * np.sin(2 * np.pi * 25 * t + rng.uniform(0, 6.28))
    e -= np.polyval(np.polyfit(t, e, 1), t)
    return e / e.std() * size_m


class Tones:
    """Sums many complex tones quickly: each is spread over a fine frequency grid, then one FFT is taken."""

    WIDTH, BETA = 6, 13.8

    def __init__(self, samples: int):
        self.n, self.grid = samples, next_fast_len(2 * samples)
        at = np.arange(-self.WIDTH // 2, self.WIDTH // 2 + 1e-9, 1 / 256)
        kernel, m = self._kernel(at), np.arange(samples) - samples // 2
        self.undo = 1 / (np.exp(-2j * np.pi * np.outer(m, at) / self.grid).real @ kernel / 256)
        self.turn = m % self.grid

    def _kernel(self, d):
        return np.exp(self.BETA * (np.sqrt(np.maximum(0, 1 - (2 * d / self.WIDTH) ** 2)) - 1))

    def __call__(self, cycles: np.ndarray, start: np.ndarray) -> np.ndarray:
        """cycles: tone frequencies in cycles per sample. start: complex value at sample 0."""
        middle = start * np.exp(2j * np.pi * cycles * (self.n // 2))
        place = cycles * self.grid
        first = np.ceil(place - self.WIDTH / 2).astype(np.int64)
        bins = first[:, None] + np.arange(self.WIDTH)
        share = self._kernel(place[:, None] - bins) * middle[:, None]
        bins = (bins % self.grid).ravel()
        total = np.bincount(bins, share.real.ravel(), self.grid) + 1j * np.bincount(bins, share.imag.ravel(), self.grid)
        return np.fft.ifft(total)[self.turn] * self.grid * self.undo


def moving_points(movers: list[dict], t: float) -> np.ndarray:
    """Points (x, y, z, amplitude) of moving objects at time t, from their stored positions."""
    out = [np.empty((0, 4))]
    for m in movers:
        pose, at = m["pose"], min(t / m["step_s"], len(m["pose"]) - 1.001)
        i = int(at)
        a, b, part = pose[i], pose[i + 1], at - i
        if np.hypot(*(b[:2] - a[:2])) > 3:  # a car starting its lane again
            part = round(part)
        x, y, z = a[:3] + part * (b[:3] - a[:3])
        turn = a[3] + part * ((b[3] - a[3] + np.pi) % (2 * np.pi) - np.pi)
        look = min(int(round(t / m["look_s"])), len(m["amplitude"]) - 1)
        amp, p = m["amplitude"][look], m["points"]
        on = amp > 0
        c, s = np.cos(turn), np.sin(turn)
        out.append(np.column_stack([x + p[on, 0] * s + p[on, 2] * c, y + p[on, 0] * c - p[on, 2] * s, z + p[on, 1], amp[on]]))
    return np.vstack(out)


def record(path: str, p: Profile, points: np.ndarray, targets: list[dict], length: float = 1.0, step: float = 0.001, noise: float = 60.0,
           motion_mm: float = 0.0, delay_mm: float = 12.0, seed: int = 1, movers: list[dict] = (), frame_s: float = 0.05, info: dict | None = None,
           rng: np.random.Generator | None = None, progress=lambda f: None) -> dict:
    """Write a recording of points (x, y, z, amplitude) and its .json description.

    Amplitude is the square root of the radar cross-section in m2. The scale of 6000 at 1 m with a noise of 60 agrees
    within 1 dB with the radar equation for 12 dBm, 10 dBi antennas, a 12 dB noise figure and 5 dB of other losses.
    Motion errors, the delay and the true targets are kept out of the processing.
    """
    if not (0.05 <= length <= 5 and 0.0002 <= step <= 0.02 and noise >= 0):
        raise ValueError("slider length must be 0.05 to 5 m, and the step 0.2 to 20 mm")
    if not 0 <= motion_mm <= 50:
        raise ValueError("the slider's wobble must be 0 to 50 mm")
    rng = rng or np.random.default_rng([seed, 1])
    x = even_track(int(round(length / step)) + 1, step)
    y = motion_error(len(x), motion_mm / 1000, rng)
    offsets, rx_phase, tones = rx_offsets(p), rng.uniform(-np.pi, np.pi, NUM_RX), Tones(p.samples)
    seeds = np.random.SeedSequence(seed).spawn(len(x))
    movers = [{**m, **{k: np.asarray(m[k], float) for k in ("points", "pose", "amplitude")}} for m in movers]
    points = np.asarray(points, float)
    if noise:  # leave out the weakest points while all of them together stay far below the noise
        level = 6000 * points[:, 3] / np.maximum(0.2, np.linalg.norm(points[:, :3], axis=1)) ** 2
        order = np.argsort(level)
        points = points[np.sort(order[np.cumsum(level[order] ** 2) > (0.03 * noise) ** 2])]

    def frame(m):
        q = np.vstack([points, moving_points(movers, m * frame_s)]) if movers else points
        out = np.empty((p.samples, 2, NUM_RX), np.float32)
        dy2 = (q[:, 1] - y[m]) ** 2 + q[:, 2] ** 2
        tx = np.sqrt((q[:, 0] - x[m]) ** 2 + dy2)
        amp = 6000 * q[:, 3] * dy2 / tx ** 4  # simple antenna pattern along the slider
        for k in range(NUM_RX):
            tau = (tx + np.sqrt((q[:, 0] - x[m] - offsets[k]) ** 2 + dy2) + 2 * delay_mm / 1000) / C
            s = tones(p.slope * tau / p.sample_rate, amp * np.exp(2j * np.pi * (p.first_sample_hz * tau - 0.5 * p.slope * tau ** 2) + 1j * rx_phase[k]))
            out[:, 0, k], out[:, 1, k] = s.real, s.imag
        r = np.random.default_rng(seeds[m])
        noisy = out + r.normal(0, noise, (p.chirps, *out.shape)) if noise else np.broadcast_to(out, (p.chirps, *out.shape))
        return np.clip(np.round(noisy), -32768, 32767).astype("<i2").tobytes()

    partial = path + ".part"
    try:
        with open(partial, "wb") as f, ThreadPoolExecutor(WORKERS) as ex:
            for a in range(0, len(x), 64):
                for data in ex.map(frame, range(a, min(a + 64, len(x)))):
                    f.write(data)
                progress(a / len(x))
            f.seek(0)
            f.write(MARK.tobytes())
        info = {"simulated": True, "step_m": step, "chirps": p.chirps, "frames": len(x), "seed": seed,
                "motion_mm": motion_mm, "delay_mm": delay_mm, "noise": noise, "targets": targets, **(info or {})}
        with open(path[:-4] + ".json", "w", encoding="utf-8") as f:
            json.dump(info, f, indent=1)
        os.replace(partial, path)
    finally:
        if os.path.exists(partial):
            os.remove(partial)
    return info


def simulate(path: str, p: Profile, scene: str = "reflectors", length: float = 1.0, step: float = 0.001, noise: float = 60.0,
             motion_mm: float = 0.0, delay_mm: float = 12.0, seed: int = 1, progress=lambda f: None) -> dict:
    """Write a recording of one of the simple scenes."""
    rng = np.random.default_rng(seed)
    points, targets = build_scene(scene, rng)
    return record(path, p, points, targets, length, step, noise, motion_mm, delay_mm, seed, info={"scene": scene}, rng=rng, progress=progress)
