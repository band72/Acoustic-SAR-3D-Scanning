"""3D points from several slider passes at different, known heights.

One straight pass gives a target's place along the slider, x, and its distance from the slider's
axis, r. With passes at heights h the distances obey

    r^2 = y^2 + (z - h)^2,   so   r^2 - h^2 = (y^2 + z^2) - 2*z*h

which is a straight line in h. Its slope gives z, above or below the slider alike, and what is left
gives y^2. The only ambiguity is the mirror image behind the slider, and the antenna faces forward.
If all passes share one height the slope is unknown, and so is z.

Heights come from the measured distances alone, not from the phase between passes. That phase repeats
every half wavelength (1.9 mm) of distance. For targets 30 dB above their background the distances are too
rough to count those repeats, and for clearer targets the slider's own placement limits the result instead.

Each pass may also be placed slightly wrong. All targets and all placement errors are solved together,
with the placement errors held to their stated sizes, so every point's uncertainty includes them.

Coordinates: x along the slider from its center, y forward, z up. Heights are in the same z.
"""

from __future__ import annotations

import csv
import dataclasses
import os
import tempfile
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

from . import core, simulate
from .core import C, NUM_RX, WORKERS, Profile, Scan

SIMULATED = "SIMULATED DATA - not a real measurement"
UNKNOWN = "ORIGIN NOT RECORDED - may be SIMULATED data"


@dataclass(frozen=True)
class Placement:
    """How well each pass is placed: one-sigma errors, independent from pass to pass."""

    height: float = 0.001  # m, error of the stated height
    forward: float = 0.001  # m, slider set down too near or too far
    along: float = 0.002  # m, start position along the slider
    turn: float = 0.0005  # radians, slider not parallel to the other passes (level or sideways)

    def __post_init__(self):
        if not all(np.isfinite(v) and v >= 0 for v in dataclasses.astuple(self)):
            raise ValueError("placement errors must be zero or more")

    def sigmas(self) -> np.ndarray:
        # A tiny floor keeps the equations solvable when an error is given as zero
        return np.maximum([self.along, self.forward, self.height, self.turn, self.turn], 1e-7)


# ---- geometry ----

def _move(points, shift, height):
    """Points as a pass sees them: along its own axis, forward and up from it.

    shift holds the pass's errors: along, forward, height, turn sideways, tilt.
    """
    dx, dy, dz = points[:, 0] - shift[0], points[:, 1] - shift[1], points[:, 2] - height - shift[2]
    return np.array([dx + shift[3] * dy + shift[4] * dz, dy - shift[3] * dx, dz - shift[4] * dx])


def _see(points, shift, height):
    """Where a pass sees points: (x, r) and the slopes against the point and against the pass's errors."""
    dx, dy, dz = points[:, 0] - shift[0], points[:, 1] - shift[1], points[:, 2] - height - shift[2]
    a, b = shift[3], shift[4]
    x, fwd, up = _move(points, shift, height)
    r = np.hypot(fwd, up)
    c, s, one = fwd / r, up / r, np.ones(len(points))
    by_point = np.array([[one, a * one, b * one], [-c * a - s * b, c, s]])
    by_shift = np.array([[-one, -a * one, -b * one, dy, dz], [c * a + s * b, -c, -s, -c * dx, -s * dx]])
    return x, r, by_point.transpose(2, 0, 1), by_shift.transpose(2, 0, 1)


def _adjust(points, which, pas, x, r, sx, sr, heights, placement, known=None, loose=None):
    """Least squares over all points and all placement errors at once.

    which and pas give the point and the pass of each measurement. known is (index, position, error)
    of the reference. loose is a pass whose height and forward position count as unknown.
    Returns points, pass errors, covariance of the points, normalized residuals, and the total misfit.
    """
    n, m = len(points), len(heights)
    size, prior = 3 * n + 5 * m, np.tile(placement.sigmas(), (m, 1))
    if loose is not None:
        prior[loose, 1:3] = 0.2
    points, shift = points.copy(), np.zeros((m, 5))
    weight = np.concatenate([1 / sx, 1 / sr])
    rows = np.arange(len(which))
    for _ in range(15):
        jac, miss = np.zeros((2 * len(which), size)), np.empty(2 * len(which))
        for k in range(m):
            i = rows[pas == k]
            if not len(i):
                continue
            px, pr, by_point, by_shift = _see(points[which[i]], shift[k], heights[k])
            for part, seen, value in ((0, x, px), (1, r, pr)):
                at = i + part * len(which)
                miss[at] = seen[i] - value
                jac[at[:, None], 3 * which[i][:, None] + np.arange(3)] = by_point[:, part]
                jac[at[:, None], 3 * n + 5 * k + np.arange(5)] = by_shift[:, part]
        left = miss * weight
        jac *= weight[:, None]
        normal, pull = jac.T @ jac, jac.T @ left
        d = np.arange(3 * n, size)
        normal[d, d] += (1 / prior ** 2).ravel()
        pull[d] -= (shift / prior ** 2).ravel()
        if known is not None:
            d = 3 * known[0] + np.arange(3)
            normal[d, d] += 1 / known[2] ** 2
            pull[d] += (known[1] - points[known[0]]) / known[2] ** 2
        # Scaling first keeps the inverse accurate although the units differ
        scale = 1 / np.sqrt(np.diag(normal))
        cov = np.linalg.pinv(normal * np.outer(scale, scale), rcond=1e-13, hermitian=True) * np.outer(scale, scale)
        step = cov @ pull
        points += np.clip(step[:3 * n], -0.5, 0.5).reshape(n, 3)
        shift += step[3 * n:].reshape(m, 5)
        if np.abs(step).max() < 1e-7:
            break
    blocks = np.stack([cov[3 * i:3 * i + 3, 3 * i:3 * i + 3] for i in range(n)])
    cost = left @ left + np.sum((shift / prior) ** 2)
    if known is not None:
        cost += np.sum(((known[1] - points[known[0]]) / known[2]) ** 2)
    return points, shift, blocks, left.reshape(2, -1), float(cost)


def _line(heights, r):
    """z and y from distances measured at two or more heights (y is NaN if no such point exists)."""
    slope, base = np.polyfit(heights, r ** 2 - heights ** 2, 1)
    z = -slope / 2
    return z, np.sqrt(base - z * z) if base > z * z else np.nan


# ---- how exact one measurement is ----

def _spread(p: Profile, x: np.ndarray, w: np.ndarray, r: float) -> tuple[float, float]:
    """Error of a peak's x and r, in meters, when the peak is as strong as its background.

    For a peak A times stronger in amplitude, divide by A.
    """
    def one(k, w):
        k = k - np.sum(w * k) / np.sum(w)
        return np.sqrt(np.sum((w * k) ** 2) / np.sum(w ** 2) / 2) / (np.sum(w * k * k) / np.sum(w))
    n = np.arange(p.samples)
    along = one(4 * np.pi / core.wavelength(p) * x / np.hypot(x, r), w)
    return along, one(4 * np.pi * p.slope * n / p.sample_rate / C, np.hanning(p.samples))


def _measure(scan: Scan, out: dict, targets: list[dict]) -> list[dict]:
    """Add strength and errors to each target, and measure r again without interpolation.

    The image interpolates between range bins, which pulls peaks toward the bins by up to about 1.5 mm.
    Here every sample is turned back by the target's exact delay and summed over the scan. What remains is
    a tone whose frequency is the error in r. Whatever does not fit a perfect point (noise, clutter, a
    neighbor in the same cell) counts as background and sets the error.
    """
    p, w = scan.profile, core.aperture_weights(scan) * np.exp(1j * out["phase"])
    turn, n = np.exp(-1j * out["rx_phase"]), np.arange(p.samples)
    res, hann = p.resolution(C), np.hanning(p.samples)
    per_sample = 4 * np.pi * p.slope / p.sample_rate / C  # radians per meter of r
    fine = np.linspace(-res, res, 161)
    look = np.exp(1j * per_sample * np.outer(fine, n - n.mean())) * hann
    apart = np.array([-2.5, -2, -1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2, 2.5]) * res
    block = 30

    def work(t):
        dx, near = t["x"] - scan.x, np.square(t["r"] - scan.y)
        tone = np.zeros(p.samples, complex)
        for k, offset in enumerate(core.rx_offsets(p)):
            tau = (np.sqrt(dx ** 2 + near) + np.sqrt((dx - scan.rx_sign * offset) ** 2 + near) + 2 * scan.delay_m) / C
            start = w * turn[k] * np.exp(-2j * np.pi * (p.first_sample_hz * tau - 0.5 * p.slope * tau ** 2))
            step = -2j * np.pi * p.slope * tau / p.sample_rate
            inside = np.exp(np.outer(step, n[:block]))
            for a in range(0, p.samples, block):
                part = scan.echo[:, k, a:a + block]
                tone[a:a + block] += (start * np.exp(step * a)) @ (part * inside[:, :part.shape[1]])
        # The tone is exp(+j * per_sample * dr * n), so look for it with the opposite turn
        power = np.abs(np.conj(look) @ tone)
        i = int(np.argmax(power))
        if not 0 < i < len(fine) - 1:  # the side of something stronger, not a target
            return None
        a, b, c = power[i - 1:i + 2]
        dr = fine[i] + 0.5 * (a - c) / min(a - 2 * b + c, -1e-12) * (fine[1] - fine[0])
        views = np.exp(-1j * per_sample * np.outer(dr + apart, n - n.mean())) * hann
        seen, ideal = views @ tone, views @ np.exp(1j * per_sample * dr * (n - n.mean()))
        size = np.vdot(ideal, seen) / np.vdot(ideal, ideal).real
        back = np.sqrt(np.mean(np.abs(seen - size * ideal) ** 2)) / hann.sum()
        ratio = max(abs(size) / back, 1.0) if back > 0 else 1e6
        ex, er = _spread(p, dx, np.abs(w), t["r"])
        # No echo is a perfect point and no path is perfectly known, so errors never go below a floor
        return dict(t, r=float(t["r"] + dr), strength=float(20 * np.log10(abs(size) / NUM_RX / np.abs(w).sum() + 1e-12)), clear=float(20 * np.log10(ratio)),
                    ex=float(np.hypot(ex / ratio, 0.0002)), er=float(np.hypot(er / ratio, 0.0001)))

    with ThreadPoolExecutor(WORKERS) as ex:
        return [t for t in ex.map(work, targets) if t]


def _entropy(image: np.ndarray) -> float:
    """Lower means better focused. Unlike core.sharpness, merging several targets into one does not lower it."""
    power = np.abs(image.astype(np.complex128)) ** 2
    power /= power.sum()
    return float(-np.sum(power * np.log(power + 1e-30)))


def _wobble(scan: Scan, lines: np.ndarray, image: np.ndarray, rx_phase: np.ndarray, xs: np.ndarray, rs: np.ndarray, rows: int = 8) -> tuple[np.ndarray, float]:
    """Movement toward the scene, in m per frame, that focuses the brightest rows best, and its largest single step.

    The same steps as core.autofocus with another goal. That one maximizes |image|^4, which rewards
    merging equal targets at the same r into one false bright one; the distances are then wrong by
    millimeters. Maximizing p*log(p) of the pixel powers p does not. It is convex too, so every step improves it.
    """
    score = (np.abs(image.astype(np.complex128)) ** 4).sum(axis=1)  # overflows in single precision
    chosen, gap = [], max(1, int(round(scan.profile.resolution(C) / (rs[1] - rs[0]))))
    for i in np.argsort(score)[::-1]:
        if score[i] < score.max() * 1e-4 or len(chosen) == rows:
            break
        if all(abs(i - j) >= gap for j in chosen):
            chosen.append(i)
    px, pr, n = np.tile(xs, len(chosen)), np.repeat(rs[chosen], len(xs)), len(scan.x)
    turn = np.exp(-1j * rx_phase).astype(np.complex64)

    def work(idx):
        return sum(turn[k] * g for k, g in enumerate(core._contributions(scan, lines, px[idx], pr[idx])))

    with ThreadPoolExecutor(WORKERS) as ex:
        g = np.concatenate(list(ex.map(work, np.array_split(np.arange(len(px)), max(1, len(px) * n // core.BLOCK))))) * core.aperture_weights(scan)
    g /= np.abs(g).max()
    z, conj = np.ones(n, np.complex64), np.conj(g.T)
    for width in (n / 16, n / 32, n / 64, n / 128, n / 256, 0):
        t = np.arange(-int(3 * width), int(3 * width) + 1)
        kernel = np.exp(-0.5 * (t / width) ** 2) if width >= 1 else None
        for _ in range(12):
            value = g @ z
            power = np.abs(value) ** 2
            grad = conj @ (value * np.log(np.maximum(power / (0.3 * power.mean()), 1)))
            if kernel is not None:
                grad = np.convolve(grad, kernel)[len(t) // 2:len(t) // 2 + n]
            z = np.where(np.abs(grad) > 0, np.exp(1j * np.angle(grad)), z).astype(np.complex64)
    good, to_m = scan.good, core.wavelength(scan.profile) / (4 * np.pi)
    move = np.unwrap(np.angle(z[good])) * to_m
    step = float(np.abs(np.diff(move)).max())
    move -= np.polyval(np.polyfit(scan.x[good], move, 1), scan.x[good])
    return np.interp(np.arange(n), np.flatnonzero(good), move), step


def pass_targets(scan: Scan, x: tuple[float, float], r: tuple[float, float], focus: bool = True, depth_db: float = 25.0, progress=lambda f, t: None) -> dict:
    """Targets of one pass: x, r (from this pass's own axis), strength in dB, and errors ex and er."""
    xs, rs, coarse = core.make_grid(scan, *x, *r)
    out = core.form_image(scan, xs, rs, False, lambda f, t: progress(f / (3 if focus else 1), t))
    half, focused, slipped, power = core.wavelength(scan.profile) / 2, False, False, np.abs(out["image"]).astype(float) ** 2
    # Noise alone peaks about 12 dB above its median; focusing on it would only invent a wobble
    weak = focus and power.max() < 100 * np.median(power)
    for i in range(2 if focus and not weak else 0):
        progress((i + 1) / 3, "Correcting the slider's wobble")
        # As a movement, not just a phase, the correction also reaches the measured distance
        move, step = _wobble(scan, out["lines"], out["image"], out["rx_phase"], xs, rs)
        moved = dataclasses.replace(scan, y=scan.y + move)
        stack = core.backproject(moved, out["lines"], xs, rs)
        rx = core.align_receivers(stack)
        image = core.combine(stack, rx)
        if _entropy(image) >= _entropy(out["image"]):
            break
        scan, out, focused = moved, dict(out, image=image, rx_phase=rx), True
        slipped |= step > 0.3 * half  # steps of half this repeat look the same in either direction
    near = 1.6 * core.cross_resolution(scan.profile, scan.aperture, float(rs.mean())), 1.6 * scan.profile.resolution(C)
    found = core.refine(scan, out, core.find_targets(out["image"], xs, rs, *near, depth_db), xs, rs, *near)
    targets = [t for t in _measure(scan, out, found) if t["clear"] > 12]
    if focused:  # what the correction leaves behind, measured on simulated scans
        for t in targets:
            t["er"] = float(np.hypot(t["er"], 0.00015))
    if slipped:
        # The movement may be wrong by half a wavelength from some frame on, which also turns the image
        for t in targets:
            t["er"], t["ex"] = float(np.hypot(t["er"], half)), float(np.hypot(t["ex"], 1.5 * half / scan.aperture * t["r"]))
    return {"targets": targets, "coarse": coarse, "focused": focused, "slipped": slipped, "weak": bool(weak)}


# ---- which targets belong together ----

def _groups(seen, heights, bias, placement, z, needed, cross):
    """Sets of measurements, one per pass at most, that fit one point. Returns the sets and the rejected ones."""
    m, found = len(heights), {}
    order = sorted(((i, j) for i in range(m) for j in range(i + 1, m)), key=lambda q: -abs(heights[q[1]] - heights[q[0]]))

    def loose(t):  # error of a distance before the placement errors are solved
        return np.sqrt(t["er"] ** 2 + placement.forward ** 2 + placement.height ** 2 + (placement.turn * t["x"]) ** 2)

    def loose_x(t):
        return np.sqrt(t["ex"] ** 2 + placement.along ** 2 + (placement.turn * t["r"]) ** 2)

    def together(a, b):
        gap = max(3 * np.hypot(loose_x(a), loose_x(b)), 0.5 * cross)
        return abs(a["x"] - b["x"]) < gap and abs(a["strength"] - b["strength"]) < 10

    for i, j in order:
        h = heights[[i, j]]
        if abs(h[1] - h[0]) < 1e-6:
            continue
        for a, ta in enumerate(seen[i]):
            for b, tb in enumerate(seen[j]):
                if not together(ta, tb):
                    continue
                r = np.array([ta["r"] - bias[i], tb["r"] - bias[j]])
                slack = 3 * r.max() * np.hypot(loose(ta), loose(tb)) / abs(h[1] - h[0])
                height, y = _line(h, r)
                if np.isnan(y) and slack > abs(height) - r.max():  # possible once errors are allowed for
                    height, y = float(np.clip(height, *z)), 0.1
                if np.isnan(y) or not z[0] - slack < height < z[1] + slack:
                    continue
                group = {i: a, j: b}
                for k in range(m):
                    if k in group:
                        continue
                    want = np.hypot(y, height - heights[k])
                    # The pair's own error grows with the distance from its two heights
                    share = (heights[k] - h[0]) / (h[1] - h[0])
                    def far(t):
                        return abs(t["r"] - bias[k] - want) / np.sqrt(loose(t) ** 2 + (share * loose(tb)) ** 2 + ((1 - share) * loose(ta)) ** 2)
                    fits = [(far(t), c) for c, t in enumerate(seen[k]) if together(ta, t) and far(t) < 4]
                    if fits:
                        group[k] = min(fits)[1]
                key = tuple(sorted(group.items()))
                if key not in found:
                    ts = [seen[k][c] for k, c in key]
                    hs, rs = heights[[k for k, _ in key]], np.array([t["r"] - bias[k] for t, (k, _) in zip(ts, key)])
                    zz, _ = _line(hs, rs)
                    fit = np.polyval(np.polyfit(hs, rs ** 2 - hs ** 2, 1), hs)
                    off = (rs ** 2 - hs ** 2 - fit) / (2 * rs * [loose(t) for t in ts])
                    px = np.array([t["x"] for t in ts])
                    wx = np.array([1 / loose_x(t) ** 2 for t in ts])
                    off_x = (px - np.sum(px * wx) / wx.sum()) * np.sqrt(wx)
                    found[key] = {"key": key, "z": zz, "misfit": float(off @ off + off_x @ off_x)}
    best, kept, lost = sorted(found.values(), key=lambda g: (-len(g["key"]), g["misfit"])), [], []
    used, doubtful = {}, set()
    for g in best:
        rivals = {used[q] for q in g["key"] if q in used}
        if not rivals:
            for q in g["key"]:
                used[q] = len(kept)
            kept.append(g)
        else:
            for n in rivals:  # as good as one already chosen: neither can be trusted
                if len(kept[n]["key"]) == len(g["key"]) and g["misfit"] - kept[n]["misfit"] < 9:
                    doubtful.add(n)
    good = []
    for n, g in enumerate(kept):
        if n in doubtful:
            lost.append((g, "several targets could belong together; add a pass at another height"))
        elif len(g["key"]) < needed:
            lost.append((g, f"seen in only {len(g['key'])} of {m} passes"))
        else:
            good.append(g)
    return good, lost


# ---- the point cloud ----

def point_cloud(passes: list[tuple[Scan, float]], x: tuple[float, float], r: tuple[float, float], z: tuple[float, float] = (-3.0, 5.0),
                focus: bool = True, depth_db: float = 25.0, simulated: bool | None = None, progress=lambda f, t: None, **how) -> dict:
    """Solve a 3D point for every target seen in enough passes.

    passes     (scan, height in m) for each pass; heights are up, in the same frame as z
    x, r       image area in m: along the slider, and distance from the middle of the passes
    z          lowest and highest target height to accept
    focus      correct each pass's wobble
    depth_db   how far below the brightest target to look
    simulated  say False for a real recording; scans made by simulate_passes are always marked
    how        placement, reference, reference_error and max_error: see solve_heights, which also
               describes the result
    """
    return solve_heights(measure_passes(passes, x, r, z, focus, depth_db, simulated, progress), **how)


def measure_passes(passes, x, r, z=(-3.0, 5.0), focus=True, depth_db=25.0, simulated=None, progress=lambda f, t: None) -> dict:
    """The slow half of point_cloud: image every pass and list its targets."""
    if len(passes) < 2:
        raise ValueError("height needs at least two passes at different heights")
    heights = np.array([float(h) for _, h in passes])
    if not np.isfinite(heights).all():
        raise ValueError("every pass needs a height")
    if not z[1] > z[0]:
        raise ValueError("the highest target height must be above the lowest")
    if np.ptp(heights) < 1e-6:
        raise ValueError("all passes are at the same height, so they cannot tell height from distance")
    if len({s.profile for s, _ in passes}) > 1:
        raise ValueError("all passes must use the same radar profile")
    if not (x[1] > x[0] and r[1] > r[0] > 0.2):
        raise ValueError("the image area must have positive size and start at least 0.2 m away")
    says = [s.info.get("simulated") for s, _ in passes]
    if any(says):  # a scan that says it is simulated always counts
        simulated = True
    elif simulated is None and None not in says:
        simulated = False
    middle, m = float(heights.mean()), len(passes)

    p, warnings = passes[0][0].profile, []
    # A target moves in r from pass to pass, so image a little more than asked
    steep = min(1.0, max(abs(z[0] - middle), abs(z[1] - middle)) / r[0])
    edge = steep * np.abs(heights - middle).max() + 0.1
    area = max(0.21, r[0] - edge), min(r[1] + edge, 0.95 * p.max_range(C))
    seen = []
    for i, (scan, _) in enumerate(passes):
        got = pass_targets(scan, x, area, focus, depth_db, lambda f, t, i=i: progress((i + f) / m, f"Pass {i + 1} of {m}: {t}"))
        if got["coarse"]:
            warnings.append(f"Pass {i + 1}: the image area is large, so some targets may be missed. Choose a smaller area.")
        if got["slipped"]:
            warnings.append(f"Pass {i + 1}: the wobble could not be followed from frame to frame, so its distances may be off by {core.wavelength(p) * 500:.0f} mm. Move slower or shorten the frame period.")
        if got["weak"]:
            warnings.append(f"Pass {i + 1}: no target is clear enough to correct the slider's wobble.")
        seen.append(got["targets"])
    cross = max(core.cross_resolution(p, s.aperture, r[1]) for s, _ in passes)
    return {"seen": seen, "heights": heights, "area": (x, r, z), "edge": edge, "cross": cross, "profile": p, "warnings": warnings, "simulated": simulated}


def solve_heights(measured: dict, placement: Placement = Placement(), reference: tuple[float, float, float] | None = None,
                  reference_error: float = 0.002, max_error: float = 0.25) -> dict:
    """The fast half of point_cloud: match the targets of measure_passes and solve their positions.

    placement  how well the slider was placed in each pass
    reference  known (x, y, z) of one clear reflector, which removes most of the placement error
    reference_error  one-sigma error of that position (m)
    max_error  points with a larger expected height error (m) are left out

    Returns points (x, y, z, strength in dB, error_z = one sigma in m, passes used, reference or not),
    left_out (x, r, reason, error_z or None), warnings, simulated (None if unknown), heights, and the
    solved shifts (along, forward, height in m) of each pass.
    """
    seen, heights, (x, r, z), edge, cross, p = (measured[k] for k in ("seen", "heights", "area", "edge", "cross", "profile"))
    warnings, simulated = list(measured["warnings"]), measured["simulated"]
    span, middle, m = float(np.ptp(heights)), float(heights.mean()), len(heights)
    if reference is not None and not (len(reference) == 3 and np.isfinite(reference).all() and reference_error > 0):
        raise ValueError("the reference needs x, y and z, and an error above zero")
    bias, ref_group = np.zeros(m), None
    if reference is not None:
        ref, ref_group = np.array(reference, float), {}
        for k in range(m):
            want = np.hypot(ref[1], ref[2] - heights[k])
            gate_x = 3 * np.sqrt(placement.along ** 2 + (placement.turn * want) ** 2 + reference_error ** 2) + cross
            gate_r = 3 * np.sqrt(placement.forward ** 2 + placement.height ** 2 + reference_error ** 2) + p.resolution(C) / 2
            fits = [(-t["strength"], c) for c, t in enumerate(seen[k]) if abs(t["x"] - ref[0]) < gate_x and abs(t["r"] - want) < gate_r]
            if fits:
                ref_group[k] = min(fits)[1]
                bias[k] = seen[k][ref_group[k]]["r"] - want
            else:
                warnings.append(f"Pass {k + 1}: the reference reflector was not found where it should be.")
        if len(ref_group) < 2:
            raise ValueError("the reference reflector was not found in at least two passes; check its position and the image area")

    tight = placement
    if ref_group:  # what is left of the forward error for targets up to 25 degrees higher or lower
        tight = dataclasses.replace(placement, forward=0.1 * placement.forward + max(seen[k][c]["er"] for k, c in ref_group.items()))
    needed = max(2, m - m // 4)
    groups, lost = _groups(seen, heights, bias, tight, z, needed, cross)
    if ref_group:
        claimed = set(ref_group.items())
        groups = [{"key": tuple(sorted(ref_group.items())), "z": reference[2]}] + [g for g in groups if not claimed & set(g["key"])]
        lost = [(g, why) for g, why in lost if not claimed & set(g["key"])]

    def first(g):
        t = [seen[k][c] for k, c in g["key"]]
        hs, rs = heights[[k for k, _ in g["key"]]], np.array([q["r"] - bias[k] for q, (k, _) in zip(t, g["key"])])
        height = float(np.clip(g["z"], *z))
        return float(np.mean([q["x"] for q in t])), float(np.sqrt(max(np.mean(rs ** 2 - (height - hs) ** 2), 0.01))), height

    def left(g, why, error=None):
        a, b, c = first(g)
        return {"x": a, "r": float(np.hypot(b, c - middle)), "reason": why, "error_z": error}

    left_out = [left(g, why) for g, why in lost]
    matched = {q for g in [*groups, *(g for g, _ in lost)] for q in g["key"]}
    for k in range(m):
        for c, t in enumerate(seen[k]):
            if (k, c) not in matched and x[0] <= t["x"] <= x[1] and r[0] <= t["r"] <= r[1] and all(abs(t["x"] - q["x"]) > cross or abs(t["r"] - q["r"]) > edge for q in left_out):
                left_out.append({"x": t["x"], "r": t["r"], "reason": "no clear match in the other passes", "error_z": None})
    from scipy.stats import chi2
    moved, sure, disagree = [], False, 0  # passes that may be placed wrong; targets left out because the passes disagree
    while groups:
        flat = [(i, k, seen[k][c]) for i, g in enumerate(groups) for k, c in g["key"]]
        which, pas = np.array([q[0] for q in flat]), np.array([q[1] for q in flat])
        values = [np.array([q[2][name] for q in flat]) for name in ("x", "r", "ex", "er")]
        known = (0, np.array(reference, float), reference_error) if ref_group else None
        many, begin = np.bincount(which, minlength=len(groups)), np.array([first(g) for g in groups])

        def solve(loose=None):
            points, shift, cov, miss, cost = _adjust(begin, which, pas, *values, heights, placement, known, loose)
            chance = chi2.sf(np.bincount(which, (miss ** 2).sum(axis=0), len(groups)), 2 * many - 3)
            if ref_group:
                chance[0] = 1.0
            return points, shift, cov, chance, cost
        solved, shift, cov, chance, cost = solve()
        error = np.sqrt(cov[:, 2, 2])
        worst = int(np.argmin(chance))
        # One pass placed wrong disturbs all targets alike, a wrong match only its own
        if (m > 2 or ref_group) and len(groups) > 1 and (chance[worst] > 1e-4 or np.sum(chance < 1e-2) > 1):
            tries = [solve(k) for k in range(m)]
            fits = [k for k in range(m) if tries[k][3].min() > 1e-4]
            best = min(fits, key=lambda k: tries[k][4], default=None)
            if best is not None and cost - tries[best][4] > 9:  # by chance about once in 50 scans; above 14 once in 1000
                sure = cost - tries[best][4] > 14
                moved = [k for k in fits if tries[k][4] < tries[best][4] + 9]
                solved, shift = tries[best][:2]
                # Every pass that could be the wrong one gives other heights; the error covers them all
                error = np.max([np.abs(tries[k][0][:, 2] - solved[:, 2]) + np.sqrt(tries[k][2][:, 2, 2]) for k in moved], axis=0)
                break
        if chance[worst] > 1e-4:
            break
        left_out.append(left(groups.pop(worst), "the passes disagree about this target"))
        disagree += 1

    points = []
    for i, g in enumerate(groups):
        (px, py, pz), off = solved[i], float(error[i])
        away = np.hypot(py, pz - middle)
        if not (x[0] <= px <= x[1] and r[0] <= away <= r[1]):
            continue
        if off > max_error:
            left_out.append(left(g, f"the height error is above {max_error:g} m", off))
        elif not z[0] <= pz <= z[1] or py <= 0:
            left_out.append(left(g, "outside the allowed heights", off))
        else:
            strength = float(np.mean([seen[k][c]["strength"] for k, c in g["key"]]))
            points.append({"x": float(px), "y": float(py), "z": float(pz), "strength": strength, "error_z": off,
                           "passes": len(g["key"]), "reference": bool(ref_group) and i == 0})
    top = max((q["strength"] for q in points), default=0.0)
    for q in points:
        q["strength"] -= top
    points.sort(key=lambda q: -q["strength"])

    if len(moved) == 1:
        warnings.append(f"Pass {moved[0] + 1} {'seems to be' if sure else 'may be'} placed wrong by more than the stated error. Check its height and its distance from the scene. The heights were computed without trusting it.")
    elif not moved and disagree and disagree >= len(groups) - bool(ref_group):
        warnings.append("The passes disagree about most targets, so one of them may be placed wrong. Check the slider heights.")
    elif moved:
        warnings.append(f"One of the passes {'seems to be' if sure else 'may be'} placed wrong, but these targets do not show which ({', '.join(str(k + 1) for k in moved)}). Check the slider heights. The stated height errors were enlarged to allow for it.")
    typical = float(np.median([q["error_z"] for q in points])) if points else None
    if typical is None or typical > 0.05:
        size = "No target has a reliable height" if typical is None else f"Heights are uncertain by about {typical * 100:.0f} cm"
        warnings.append(f"{size}. The passes are {span * 100:.1f} cm apart in height; use a larger spacing" + (" or a reference reflector." if reference is None else "."))
    if m == 2:
        warnings.append("With only two passes a wrong match cannot be noticed. A third height makes the result safer.")
    if reference is None:
        warnings.append("No reference reflector: an error in how the slider was placed tilts all heights together.")
    return {"points": points, "left_out": left_out, "warnings": warnings, "simulated": simulated, "heights": heights.tolist(),
            "shifts": shift[:, :3].tolist() if groups else np.zeros((m, 3)).tolist()}


def plan_heights(p: Profile, heights: list[float], distance: float, clear_db: float = 30.0, length: float = 1.0, target_z: float = 0.0,
                 side: float = 0.0, placement: Placement = Placement(), reference: bool = False, wanted: float = 0.05) -> dict:
    """Expected height error (one sigma, m) of a target at `distance` in front of the slider.

    clear_db is how far the target stands out from its background in the image. `side` is its x; a slider
    that is not parallel in each pass matters more off to the side. A reference is assumed straight ahead.
    """
    heights = np.array([float(h) for h in heights])
    if len(heights) < 2:
        raise ValueError("height needs at least two passes")
    if not (np.isfinite([*heights, distance, clear_db, length, target_z, side, wanted]).all() and distance > 0.2 and length > 0 and wanted > 0):
        raise ValueError("distance, slider length and wanted accuracy must be more than zero")
    span, res, problems = float(np.ptp(heights)), p.resolution(C), []
    out = {"span": span, "error_z": None, "wanted": wanted, "problems": problems, "from_noise": None,
           "phase_repeat": None, "separates": None}
    if span < 1e-6:
        problems.append("All passes are at the same height, so height cannot be measured.")
        return out
    track = np.linspace(-length / 2, length / 2, 201)
    away = float(np.hypot(distance, target_z - heights.mean()))
    ex, er = _spread(p, track, 0.54 + 0.46 * np.cos(2 * np.pi * track / length), away)
    ratio = 10 ** (clear_db / 20)
    ex, er = np.hypot(ex / ratio, 0.0002), np.hypot(er / ratio, 0.0001)

    def error(place, with_reference):
        points = np.array([[side, distance, target_z]] + ([[0.0, distance, target_z]] if with_reference else []))
        n, m = len(points), len(heights)
        which, pas = np.repeat(np.arange(n), m), np.tile(np.arange(m), n)
        x, r = points[which, 0], np.hypot(points[which, 1], points[which, 2] - heights[pas])
        known = (1, points[1], 0.002) if with_reference else None
        return float(np.sqrt(_adjust(points, which, pas, x, r, np.full(n * m, ex), np.full(n * m, er), heights, place, known)[2][0, 2, 2]))

    out["error_z"] = error(placement, reference)
    out["from_noise"] = error(Placement(0, 0, 0, 0), False)
    out["phase_repeat"] = core.wavelength(p) * away / (2 * span)
    out["separates"] = float(res * away / span)
    if out["error_z"] > wanted:
        text = f"Heights would be uncertain by about {out['error_z'] * 100:.1f} cm. Use a larger height difference between the passes"
        problems.append(text + ("." if reference else ", or put a reflector at a measured position in the scene."))
    if len(np.unique(np.round(heights, 4))) < len(heights):
        problems.append("Two passes share a height. That lowers noise but does not help match targets.")
    if len(np.unique(np.round(heights, 4))) == 2:
        problems.append("With two heights a wrong match between targets cannot be noticed. A third height is safer.")
    if span > 0.5 * distance:
        problems.append("The heights differ by more than half the distance. Targets can look different from each height and fail to match.")
    if clear_db < 15:
        problems.append("The target barely stands out from its background, so it may be missed or misplaced.")
    if distance > 0.95 * p.max_range(C):
        problems.append(f"This radar profile reaches {0.95 * p.max_range(C):.1f} m.")
    return out


# ---- test data ----

def simulate_passes(p: Profile, points: np.ndarray, heights: list[float], length: float = 0.6, step: float = 0.0015, noise: float = 60.0,
                    motion_mm: float = 0.0, shifts: np.ndarray | None = None, seed: int = 1) -> list[tuple[Scan, float]]:
    """Simulated passes over points (x, y, z, amplitude), ready for point_cloud.

    shifts holds each pass's hidden placement errors: along, forward, height (m), turn, tilt (radians).
    The returned heights are the stated ones, without those errors.
    """
    points, passes = np.asarray(points, float), []
    with tempfile.TemporaryDirectory() as folder:
        for k, h in enumerate(heights):
            shift = np.zeros(5) if shifts is None else np.asarray(shifts[k], float)
            seen = points.copy()  # as this pass sees them, with itself at height 0
            seen[:, :3] = _move(points, shift, h).T
            path = os.path.join(folder, f"{k}.bin")
            info = simulate.record(path, p, seen, [], length, step, noise, motion_mm, 0.0, seed * 1000 + k)
            scan = core.load_scan(path, p, core.even_track(info["frames"], step))
            passes.append((dataclasses.replace(scan, info={"simulated": True}), float(h)))
    return passes


# ---- files ----

def _origin(cloud: dict) -> str | None:
    return SIMULATED if cloud["simulated"] else UNKNOWN if cloud["simulated"] is None else None


COLUMNS = ("x", "y", "z", "strength", "error_z", "passes")


def write_csv(path: str, cloud: dict) -> None:
    with open(path, "w", encoding="utf-8", newline="") as f:
        if _origin(cloud):
            f.write(f"# {_origin(cloud)}\n")
        out = csv.writer(f)
        out.writerow(["x_m", "y_m", "z_m", "strength_db", "error_z_m", "passes"])
        for q in cloud["points"]:
            out.writerow([*(f"{q[c]:.5f}" for c in COLUMNS[:3]), f"{q['strength']:.2f}", f"{q['error_z']:.5f}", q["passes"]])


def write_ply(path: str, cloud: dict) -> None:
    head = ["ply", "format ascii 1.0", *([f"comment {_origin(cloud)}"] if _origin(cloud) else []),
            "comment Radar SAR Suite, meters; strength in dB, error_z is one sigma", f"element vertex {len(cloud['points'])}",
            *(f"property float {c}" for c in COLUMNS[:-1]), "property int passes", "end_header"]
    rows = [" ".join([*(f"{q[c]:.5f}" for c in COLUMNS[:-1]), str(q["passes"])]) for q in cloud["points"]]
    with open(path, "w", encoding="ascii", newline="\n") as f:
        f.write("\n".join(head + rows) + "\n")


def write_dxf(path: str, cloud: dict, layer: str = "SAR_POINTS") -> None:
    """3D points on one layer, in meters. Data that is not known to be real says so in the layer name and a text."""
    import ezdxf
    origin = _origin(cloud)
    if origin:
        layer = ("SIMULATED_" if cloud["simulated"] else "MAYBE_SIMULATED_") + layer
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.M
    doc.header["$PDMODE"], doc.header["$PDSIZE"] = 3, 0.05  # small crosses instead of invisible dots
    doc.layers.add(layer, color=1 if origin else 3)
    space = doc.modelspace()
    for q in cloud["points"]:
        space.add_point((q["x"], q["y"], q["z"]), dxfattribs={"layer": layer})
    if origin:
        doc.header.custom_vars.append("Origin", origin)
        space.add_text(origin, height=0.1, dxfattribs={"layer": layer, "insert": (0, 0, 0)})
    doc.saveas(path)
