"""A radar carried past a scene while walking: simulated echoes, imaging in short pieces, and one joined map.

The person walks along x and the radar looks sideways, along y. Each short piece of the walk works like a slider.
Its positions come from a tracker (for example a laser scanner with a motion sensor), which makes two kinds of error:
    drift    slow, over seconds: it moves and turns whole pieces, so points land in the wrong place
    jitter   quick, within a piece: it blurs the image, and autofocus can remove part of it

The radar's height above the ground is taken from the tracker, so every pixel lies on the ground.

Left out: turning of the radar in the hand, errors in its mounting next to the tracker, uneven ground, and
multiple bounces. Real walks will be worse.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

from . import core
from .core import C, NUM_RX, WORKERS, Profile, Scan
from .simulate import Tones

CARRY = 1.2  # m, height of the radar above the ground
STEPS = 1.9  # steps per second
PIECE = 0.6  # m of walking in one image
VIEW = 25.0  # degrees to each side that the pieces use
AREA = (2.5, 6.5)  # m beside the path that are mapped
DRIFT_S, JITTER_S = 2.0, 0.05  # how long tracking errors last (one sigma of the smoothing)
REACH = 0.25  # m, a point this close to a reflector counts as finding it


@dataclass
class Walk:
    profile: Profile
    echo: np.ndarray  # (frame, receiver, sample) complex64
    time: np.ndarray  # s, middle of each chirp
    path: np.ndarray  # true x, y, z of the radar at those times
    targets: list[dict]  # reflectors, all on the ground (z = 0)
    delay_m: float


def smooth_noise(frames: int, width: float, rng: np.random.Generator) -> np.ndarray:
    """Three columns of random movement with an RMS of 1 that change over about `width` frames."""
    half = int(np.ceil(4 * width))
    kernel = np.exp(-0.5 * (np.arange(-half, half + 1) / max(width, 1e-6)) ** 2)
    kernel /= np.sqrt(np.sum(kernel ** 2))
    noise = rng.normal(size=(3, frames + 2 * half))
    return np.array([np.convolve(row, kernel, "valid") for row in noise]).T


def gait(t: np.ndarray, speed: float, sway: float, rng: np.random.Generator) -> np.ndarray:
    """Where a walking person's hands carry the radar: uneven speed, bobbing with each step, swaying with each pair, and a tremor."""
    a, w = rng.uniform(0, 2 * np.pi, 9), 2 * np.pi * STEPS
    x = speed * t + 0.08 * speed / w * np.sin(w * t + a[0])
    y = sway * 0.75 * np.sin(w / 2 * t + a[1]) + sway * 0.15 * np.sin(w * t + a[2])
    z = CARRY + sway * np.sin(w * t + a[3]) + sway * 0.2 * np.sin(2 * w * t + a[4])
    tremor = [0.0003 * np.sin(2 * np.pi * f * t + p) for f, p in zip((8.3, 9.1, 9.7), a[5:8])]
    return np.array([x, y, z]).T + np.array(tremor).T


def scene(length: float, rng: np.random.Generator) -> tuple[np.ndarray, list[dict]]:
    """Reflectors about every 80 cm along the walk, and weak ground clutter. Returns points (x, y, z, amplitude) and the reflectors."""
    n = max(3, int(length / 0.8))
    x = (np.arange(n) + 0.5) / n * length + rng.uniform(-0.15, 0.15, n)
    y = np.array([3.0, 4.6, 5.8, 3.8])[np.arange(n) % 4] + rng.uniform(-0.2, 0.2, n)
    many = int(45 * (length + 6))
    ground = np.column_stack([rng.uniform(-3, length + 3, many), rng.uniform(1.5, 9, many), np.zeros(many), rng.rayleigh(0.02, many)])
    targets = [{"name": f"Reflector {i + 1}", "x": float(a), "y": float(b)} for i, (a, b) in enumerate(zip(x, y))]
    return np.vstack([np.column_stack([x, y, np.zeros(n), np.ones(n)]), ground]), targets


def simulate(p: Profile, length: float = 5.0, speed: float = 1.2, frame_s: float = 0.001, sway: float = 0.02, noise: float = 60.0,
             delay_m: float = 0.012, seed: int = 1, progress=lambda f: None) -> Walk:
    """Echoes of a walk past the scene. One chirp per frame, and the radar keeps moving during each chirp."""
    if not (2 <= length <= 15 and 0.2 <= speed <= 3 and 0 <= sway <= 0.06):
        raise ValueError("the walk must be 2 to 15 m long, at 0.2 to 3 m/s, with 0 to 60 mm of bobbing")
    if frame_s < 0.00075:
        raise ValueError("the frame period must be at least 0.75 ms")
    widest = core.wavelength(p) / 4 / np.sin(np.radians(VIEW))
    if 1.08 * speed * frame_s > widest:
        raise ValueError(f"at that speed the radar moves too far between frames. Use a frame period of {widest / speed / 1.08 * 1000:.2f} ms or less")
    rng = np.random.default_rng([seed, 7])
    points, targets = scene(length, rng)
    frames, chirp = int(length / speed / frame_s) + 1, p.samples / p.sample_rate
    core.need_memory(frames * NUM_RX * p.samples * 8)
    start = np.arange(frames) * frame_s
    # The same random walk at the start, middle and end of every chirp
    state = rng.bit_generator.state
    path = []
    for t in (start, start + chirp / 2, start + chirp):
        rng.bit_generator.state = state
        path.append(gait(t, speed, sway, rng))
    offsets, rx_phase, tones, seeds = core.rx_offsets(p), rng.uniform(-np.pi, np.pi, NUM_RX), Tones(p.samples), np.random.SeedSequence([seed, 8]).spawn(frames)
    echo = np.empty((frames, NUM_RX, p.samples), np.complex64)

    def delays(at):
        d = points[:, :3] - at
        side = d[:, 1] ** 2 + d[:, 2] ** 2
        tx = np.sqrt(d[:, 0] ** 2 + side)
        return tx, side, [(tx + np.sqrt((d[:, 0] - o) ** 2 + side) + 2 * delay_m) / C for o in offsets]

    def work(m):
        (tx, side, first), (_, _, last) = delays(path[0][m]), delays(path[2][m])
        amp = 6000 * points[:, 3] * side / tx ** 4
        out = np.empty((NUM_RX, p.samples), complex)
        for k in range(NUM_RX):
            tau, change = first[k], (last[k] - first[k]) / p.samples  # delay at the first sample, and per sample
            out[k] = tones(p.slope * tau / p.sample_rate + p.first_sample_hz * change,
                           amp * np.exp(2j * np.pi * (p.first_sample_hz * tau - 0.5 * p.slope * tau ** 2) + 1j * rx_phase[k]))
        r = np.random.default_rng(seeds[m]).normal(0, noise, (2, *out.shape))
        real, imag = np.round(out.real + r[0]), np.round(out.imag + r[1])  # whole numbers, as the converter gives
        echo[m] = np.clip(real, -32768, 32767) + 1j * np.clip(imag, -32768, 32767)

    with ThreadPoolExecutor(WORKERS) as ex:
        for done, _ in enumerate(ex.map(work, range(frames))):
            if done % 100 == 0:
                progress(done / frames)
    return Walk(p, echo, start + chirp / 2, path[1], targets, delay_m)


def check_track(drift: float, jitter: float) -> None:
    if not (0 <= drift <= 0.2 and 0 <= jitter <= 0.02):
        raise ValueError("slow drift must be 0 to 200 mm, and quick errors 0 to 20 mm")


def track(walk: Walk, drift: float, jitter: float, seed: int = 1) -> np.ndarray:
    """The path as a tracker would report it, with these RMS errors (m) in each direction."""
    check_track(drift, jitter)
    rng, rate = np.random.default_rng([seed, 9]), 1 / np.median(np.diff(walk.time))
    return walk.path + drift * smooth_noise(len(walk.time), DRIFT_S * rate, rng) + jitter * smooth_noise(len(walk.time), JITTER_S * rate, rng)


def pieces(path: np.ndarray) -> list[slice]:
    """Overlapping stretches of the walk, PIECE long and half that apart."""
    x = np.maximum.accumulate(path[:, 0])
    starts = np.arange(x[0], x[-1] - PIECE + 1e-6, PIECE / 2)
    return [slice(int(np.searchsorted(x, a)), int(np.searchsorted(x, a + PIECE))) for a in starts]


def make_map(walk: Walk, path: np.ndarray, focus: bool = True, progress=lambda f, t: None) -> dict:
    """Image every piece of the walk with the reported path, and join them.

    Returns points (x, y, strength in dB, views, spread in m), the map's power on xs and ys, and how many pieces were focused.
    """
    p, parts = walk.profile, pieces(path)
    reach = AREA[0] * np.tan(np.radians(VIEW)) - PIECE / 2
    xs, ys = np.arange(path[0, 0], path[-1, 0], 0.01), np.linspace(*AREA, int((AREA[1] - AREA[0]) / 0.02) + 1)
    total, weight, seen, focused = np.zeros((len(ys), len(xs))), np.zeros(len(xs)), [], 0
    for i, part in enumerate(parts):
        at = path[part]
        middle = (at[0] + at[-1]) / 2
        scan = Scan(p, walk.echo[part], at[:, 0] - middle[0], at[:, 1], np.ones(len(at), bool), walk.delay_m, lift=at[:, 2])
        gx, gy, _ = core.make_grid(scan, -reach, reach, *AREA, limit=45_000)
        out = core.form_image(scan, gx, gy, focus)
        focused += out["focused"]
        # Echoes fall with the square of the distance; undo that so near and far compare
        level = np.abs(out["image"]) / core.aperture_weights(scan).sum() * (gy[:, None] ** 2 + CARRY ** 2)
        near = 1.6 * core.cross_resolution(p, scan.aperture, AREA[1]), 1.6 * p.resolution(C)
        for t in core.refine(scan, out, core.find_targets(level, gx, gy, *near), gx, gy, *near):
            if AREA[0] <= t["r"] <= AREA[1] and abs(t["x"]) <= reach:
                seen.append((t["x"] + middle[0], t["r"], level.max() * 10 ** (t["db"] / 20), i))
        inside = np.flatnonzero(np.abs(xs - middle[0]) < reach)
        col = np.interp(xs[inside] - middle[0], gx, np.arange(len(gx)))
        power = level ** 2
        a, f = np.minimum(col.astype(int), len(gx) - 2), col % 1
        rows = np.interp(ys, gy, np.arange(len(gy)))
        b, g = np.minimum(rows.astype(int), len(gy) - 2), (rows % 1)[:, None]
        wide = power[:, a] * (1 - f) + power[:, a + 1] * f
        total[:, inside] += wide[b] * (1 - g) + wide[b + 1] * g
        weight[inside] += 1
        many = sum(q[3] == i for q in seen)
        progress((i + 1) / len(parts), f"Piece {i + 1} of {len(parts)}: {many} bright point{'' if many == 1 else 's'}" + (f", autofocus {out['after'] / out['before']:.1f} times sharper" if out["focused"] else ""))
    return {"points": join(seen, len(parts)), "power": total / np.maximum(weight, 1), "xs": xs, "ys": ys, "pieces": len(parts), "focused": focused}


def join(seen: list[tuple], count: int, reach: float = 0.12, depth_db: float = 20.0) -> list[dict]:
    """One point for each target from the pieces that saw it. A target must show up in at least two pieces."""
    points, left = [], sorted(seen, key=lambda q: -q[2])
    top = left[0][2] if left else 1.0
    while left:
        x, y, size, _ = left[0]
        group, others = {}, []
        for q in left:
            if np.hypot(q[0] - x, q[1] - y) < reach:
                group.setdefault(q[3], q)  # the strongest in each piece
            else:
                others.append(q)
        left = others
        if len(group) < 2 or size < top * 10 ** (-depth_db / 20):
            continue
        at = np.array([q[:2] for q in group.values()])
        points.append({"x": float(at[:, 0].mean()), "y": float(at[:, 1].mean()), "strength": float(20 * np.log10(size / top)), "views": len(group),
                       "spread": float(np.sqrt(np.sum(at.var(axis=0))))})
    return points


def score(points: list[dict], targets: list[dict], span: tuple[float, float]) -> dict:
    """Compare the map's points with the true reflectors that the walk passed."""
    out = core.compare([{"x": q["x"], "r": q["y"]} for q in points], [t for t in targets if span[0] <= t["x"] <= span[1]], REACH)
    return {**out, "extra": len(points) - out["matched"]}
